// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
#pragma once
#include "scene_read_context.h"
#include "provider/scene/visibility_state.h"
#include "scene_attributes.h"

namespace ovr::source {
// Interpret directly into the caller's typed destination. Numeric token values
// need no repeated dictionary lookup; character values borrow acquired storage.
// Unknown tokens still go through the dictionary so invalid handles cannot be
// mistaken for an ordinary inherited/default policy.
template<class Accept>
void visitSnapshotVisibility(const SceneReadContext& source,
        const ovr::scene::TransformState& transforms, Accept&& accept) {
    auto* dictionary = ovstage_get_path_dictionary(source.sourceStage());
    const auto* numeric = source.numericSnapshot();
    const auto purpose_token = numeric ? scene_read_detail::intern_attr(source.sourceStage(), purposeAttribute) : OVX_INVALID_TOKEN;
    const auto visibility_token = numeric ? scene_read_detail::intern_attr(source.sourceStage(), visibilityAttribute) : OVX_INVALID_TOKEN;
    if (numeric && (purpose_token == OVX_INVALID_TOKEN || visibility_token == OVX_INVALID_TOKEN))
        throw std::runtime_error("Invalid visibility attribute token");
    enum class Policy { Inherit, Invisible, Included, Excluded };
    const auto classify = [](std::string_view value) {
        if (value == "invisible") return Policy::Invisible;
        if (value == "default" || value == "render") return Policy::Included;
        if (value == "guide" || value == "proxy") return Policy::Excluded;
        return Policy::Inherit;
    };
    struct Token { ovx_token_t id; Policy policy; };
    std::array<Token, 6> policies;
    size_t index = 0;
    for (const auto* name : {"invisible", "default", "render", "guide", "proxy", "inherited"}) {
        const auto id = scene_read_detail::intern_attr(source.sourceStage(), name);
        if (id == OVX_INVALID_TOKEN) throw std::runtime_error("Invalid visibility value binding");
        policies[index++] = {id, classify(name)};
    }
    const auto policy = [&](std::optional<ColumnValueView> column, const char* name) {
        if (!column || column->deleted || column->bytes().empty()) return Policy::Inherit;
        const auto& c = *column;
        if (!c.is_array && c.dtype.code == kDLUInt && c.dtype.bits == 64 && c.dtype.lanes == 1 &&
            c.bytes().size() == 8 && c.semantic == OVSTAGE_SEMANTIC_TOKEN_ID) {
            ovx_token_t token{};
            std::memcpy(&token, c.bytes().data(), sizeof(token));
            if (token == OVX_INVALID_TOKEN) return Policy::Inherit;
            for (const auto& known : policies) if (known.id == token) return known.policy;
            std::string result;
            if (!dict_token_string(dictionary, token, &result))
                throw std::runtime_error("Visibility token resolution failed");
            return classify(result);
        }
        if (c.dtype.bits == 8 && (c.dtype.code == kDLUInt || c.dtype.code == kDLInt)) {
            std::string_view result(reinterpret_cast<const char*>(c.bytes().data()), c.bytes().size());
            const auto nul = result.find('\0');
            if (nul != std::string_view::npos) result = result.substr(0, nul);
            return classify(result);
        }
        throw std::runtime_error(std::string("Unsupported visibility/purpose format: ") + name);
    };
    source.visitSnapshotPrims([&](const std::string& path, ovx_primpath_t id, const PulledColumns* columns) {
        const auto record = numeric ? numeric->recordView(id) : std::nullopt;
        if (numeric && !record) throw std::runtime_error("Missing numeric visibility record");
        const auto column = [&](const char* name, ovx_token_t token) -> std::optional<ColumnValueView> {
            if (record) return record->find(token);
            const auto found = columns->find(name);
            return found == columns->end() ? std::nullopt : std::optional(ColumnValueView(found->second));
        };
        auto parent = ovr::scene::TransformState::noParent;
        std::string_view ancestor = path;
        for (;;) {
            const auto slash = ancestor.rfind('/');
            if (slash == std::string::npos || slash == 0) break;
            ancestor = ancestor.substr(0, slash);
            parent = transforms.id(ancestor);
            if (parent != ovr::scene::TransformState::noParent) break;
        }
        const auto purpose = policy(column(purposeAttribute, purpose_token), purposeAttribute);
        accept(ovr::scene::VisibilityInput{transforms.id(path), parent,
            policy(column(visibilityAttribute, visibility_token), visibilityAttribute) == Policy::Invisible,
            purpose == Policy::Included ? ovr::scene::Purpose::Included :
            purpose == Policy::Excluded ? ovr::scene::Purpose::Excluded : ovr::scene::Purpose::Inherit});
    });
}
inline ovr::scene::VisibilityState prepareSnapshotVisibility(const SceneReadContext& source,
        const ovr::scene::TransformState& transforms, const ovr::scene::VisibilityState& previous) {
    return previous.prepare(transforms.size(), transforms.generation(), [&](const auto& accept) {
        visitSnapshotVisibility(source, transforms, accept);
    });
}
} // namespace ovr::source
