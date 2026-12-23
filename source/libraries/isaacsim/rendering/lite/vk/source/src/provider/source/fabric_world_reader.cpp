// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.

// SPDX-License-Identifier: Apache-2.0
#include "fabric_world_reader.h"
#include <ovstage/native_fabric_access.h>
#include <omni/fabric/core/interface/IPath.h>
#include <omni/fabric/core/interface/IToken.h>
#include <omni/fabric/stage/interface/IStageReaderWriter.h>
#include <cstdio>
#include <cstring>

namespace ovr::source {
struct FabricWorldReader::Impl {
    std::vector<std::string> paths;
    ovstage_instance_t* source{};
    const ovstage_native_fabric_access_v1_t* access{};
    omni::fabric::StageReaderWriterId stage{};
    omni::fabric::FabricId owner{};
    std::vector<omni::fabric::Path> nativePaths;
    omni::fabric::Token world;
    bool reported{};
    uint64_t attempts{}, accepted{};

    template<class Interface>
    static bool compatible(const void* table, uint32_t major, uint32_t minor) {
        constexpr auto expected = Interface::getInterfaceDesc().version;
        return table && major == expected.major && minor >= expected.minor;
    }
    bool readView(const ovstage_native_fabric_view_v1_t& view,
                  std::vector<scene::TransformEdit>& edits) {
        using namespace omni::fabric;
        if (view.struct_size < sizeof(view) || view.version != OVSTAGE_NATIVE_FABRIC_ACCESS_VERSION ||
            !compatible<IStageReaderWriter>(view.stage_reader_writer,
                view.stage_reader_writer_major, view.stage_reader_writer_minor) ||
            !compatible<IPath>(view.path, view.path_major, view.path_minor) ||
            !compatible<IToken>(view.token, view.token_major, view.token_minor) ||
            paths.size() != edits.size()) return false;
        const auto* srw = static_cast<const IStageReaderWriter*>(view.stage_reader_writer);
        const auto* ipath = static_cast<const IPath*>(view.path);
        const auto* itoken = static_cast<const IToken*>(view.token);
        if (stage.id != view.stage_reader_writer_id || owner.id != view.fabric_id ||
            nativePaths.size() != paths.size()) {
            // Bind strings through the attached owner's public API. Never
            // reinterpret public OVStage identities or opaque stage contexts.
            std::vector<const char*> strings;
            strings.reserve(paths.size());
            for (const auto& path : paths) strings.push_back(path.c_str());
            std::vector<Path> next(paths.size());
            const FabricId nextOwner{view.fabric_id};
            Token nextWorld;
            const char* attribute = "omni:fabric:worldMatrix";
            if (!ipath->registerStringPaths(nextOwner, {strings.data(), strings.size()},
                    {next.data(), next.size()}) ||
                !itoken->registerStringTokens(nextOwner, {&attribute, 1}, {&nextWorld, 1})) return false;
            nativePaths = std::move(next);
            world = nextWorld;
            stage = StageReaderWriterId{view.stage_reader_writer_id};
            owner = nextOwner;
        }
        for (size_t i = 0; i < nativePaths.size(); ++i) {
            const auto value = srw->getAttributeRd(stage, nativePaths[i], world);
            const Type type(value.type);
            if (!value.ptr || value.elementCount != 1 || value.elementSize != sizeof(scene::Transform) ||
                type.baseType != BaseDataType::eDouble || type.componentCount != 16 ||
                type.arrayDepth != 0 || !type.isMatrixType()) return false;
            std::memcpy(edits[i].value.data(), value.ptr, sizeof(scene::Transform));
            if (!scene::finiteMatrix(edits[i].value)) return false;
        }
        return true;
    }
};

FabricWorldReader::FabricWorldReader(std::vector<std::string> paths) : impl_(std::make_unique<Impl>()) {
    impl_->paths = std::move(paths);
}
FabricWorldReader::~FabricWorldReader() {
    if (impl_ && impl_->attempts)
        std::fprintf(stderr, "OVRNATIVEFABRIC finished attempts=%llu accepted=%llu\n",
            static_cast<unsigned long long>(impl_->attempts),
            static_cast<unsigned long long>(impl_->accepted));
}
FabricWorldReader::FabricWorldReader(FabricWorldReader&&) noexcept = default;
FabricWorldReader& FabricWorldReader::operator=(FabricWorldReader&&) noexcept = default;

bool FabricWorldReader::read(ovstage_instance_t* stage, ovstage_ordinal_t ordinal,
        std::vector<scene::TransformEdit>& edits) {
    if (!stage) return false;
    auto& reader = *impl_;
    if (reader.source != stage) {
        auto paths = std::move(reader.paths);
        reader = {};
        reader.paths = std::move(paths);
        reader.source = stage;
        const void* extension{};
        if (ovstage_query_extension(stage, OVSTAGE_NATIVE_FABRIC_ACCESS_NAME, &extension) == OVSTAGE_OK && extension) {
            const auto* access = static_cast<const ovstage_native_fabric_access_v1_t*>(extension);
            if (access->struct_size >= sizeof(*access) &&
                access->version == OVSTAGE_NATIVE_FABRIC_ACCESS_VERSION && access->visit_latest)
                reader.access = access;
        }
    }
    ++reader.attempts;
    if (!reader.access) return false;
    struct Request {
        Impl& reader;
        std::vector<scene::TransformEdit>& edits;
    } request{reader, edits};
    const auto visit = [](void* user, const ovstage_native_fabric_view_v1_t* view) noexcept {
        auto& request = *static_cast<Request*>(user);
        try {
            return view && request.reader.readView(*view, request.edits)
                ? OVSTAGE_OK : OVSTAGE_ERROR_NOT_SUPPORTED;
        } catch (...) { return OVSTAGE_ERROR_INTERNAL; }
    };
    if (reader.access->visit_latest(stage, ordinal, visit, &request) != OVSTAGE_OK) {
        reader.nativePaths.clear();
        return false;
    }
    if (!reader.reported) {
        std::fprintf(stderr, "OVRNATIVEFABRIC admitted worlds=%zu\n", reader.paths.size());
        reader.reported = true;
    }
    ++reader.accepted;
    return true;
}
} // namespace ovr::source
