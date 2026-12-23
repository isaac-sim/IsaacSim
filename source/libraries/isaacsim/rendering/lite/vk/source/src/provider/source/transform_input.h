// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
#pragma once
#include "scene_read_context.h"
#include <type_traits>
#include "provider/scene/transform_state.h"

namespace ovr::source {
// Source spelling ties retain the last spelling, matching public live-edit
// precedence. A native instance proxy additionally prefers world on a tie.
// Transform authority spellings in selection order. Lookups may recognise
// these exact pointers (kTransformNames[i]) and skip string comparison.
inline constexpr const char* kTransformNames[]{"localMatrix", "omni:fabric:localMatrix", "omni:xform",
                                               "omni:fabric:worldMatrix", "worldMatrix"};
template<class Lookup>
auto selectTransforms(const Lookup& at) {
    const auto& names = kTransformNames;
    using Value = std::decay_t<decltype(at(""))>;
    std::pair<Value, Value> result{};
    for (size_t i = 0; i < std::size(names); ++i) {
        const auto value = at(names[i]);
        if (!value || value->deleted) continue;
        auto& best = i < 3 ? result.first : result.second;
        if (!best || value->ordinal >= best->ordinal) best = value;
    }
    return result;
}
template<class Value>
Value worldAuthority(Value local, Value world, bool proxy) {
    if (!world || (local && (local->ordinal > world->ordinal ||
                            (local->ordinal == world->ordinal && !proxy)))) return {};
    return world;
}
template<class Lookup>
bool knownReset(const Lookup& at, bool* value) {
    *value = false;
    bool found = false;
    for (const char* name : {"omni:resetXformStack", "omni:fabric:resetXformStack"}) {
        const auto c = at(name);
        if (!c) continue;
        if (c->deleted || c->is_array || c->semantic != OVSTAGE_SEMANTIC_NONE ||
            (c->dtype.code != kDLBool && c->dtype.code != kDLUInt) ||
            c->dtype.bits != 8 || c->dtype.lanes != 1 || columnBytes(*c).size() != 1 || columnBytes(*c)[0] > 1)
            return false;
        const bool next = columnBytes(*c)[0] != 0;
        if (found && *value != next) return false;
        *value = next;
        found = true;
    }
    return true;
}
template<class Lookup, class Input>
void decodeTransformInput(const std::string& path, const Lookup& at, bool proxy, Input& input) {
    if (!knownReset(at, &input.reset)) throw std::runtime_error("Unknown reset state: " + path);
    const auto selected = selectTransforms(at);
    const auto world = worldAuthority(selected.first, selected.second, proxy);
    const auto value = world ? world : selected.first;
    input.authority = world ? ovr::scene::Authority::World
        : value ? ovr::scene::Authority::Local : ovr::scene::Authority::Identity;
    if (!value) return;
    if (value->deleted || value->is_array ||
        (value->semantic != OVSTAGE_SEMANTIC_MATRIX && value->semantic != OVSTAGE_SEMANTIC_NONE) ||
        value->dtype.code != kDLFloat || value->dtype.bits != 64 || value->dtype.lanes != 16 ||
        columnBytes(*value).size() != sizeof(input.value))
        throw std::runtime_error("Unsupported transform format: " + path);
    std::memcpy(input.value.data(), columnBytes(*value).data(), sizeof(input.value));
    if (!ovr::scene::finiteMatrix(input.value)) throw std::runtime_error("Non-finite transform: " + path);
}
// Bind the fixed transform field set once per numeric rebuild. Per-prim
// decoding performs no path interning, attribute-name allocation or SDK reads.
class NumericTransformInputs {
public:
    explicit NumericTransformInputs(const SceneReadContext& source) : snapshot_(source.numericSnapshot()) {
        if (!snapshot_ || !source.hasCompleteSnapshot())
            throw std::invalid_argument("Complete numeric snapshot required for transform bindings");
        for (auto& field : fields_) {
            field.token = scene_read_detail::intern_attr(source.sourceStage(), field.name);
            if (field.token == OVX_INVALID_TOKEN) throw std::runtime_error("Invalid transform attribute token");
        }
    }
    template<class Input>
    void decode(const std::string& path, ovx_primpath_t id, bool proxy, Input& input) const {
        const auto prim = snapshot_->recordView(id);
        if (!prim) throw std::invalid_argument("Unknown numeric transform prim");
        decode(path, *prim, proxy, input);
    }
    template<class Input>
    void decode(const std::string& path, NumericSnapshotRead::RecordView columns, bool proxy, Input& input) const {
        decodeTransformInput(path, [&](const char* name) -> std::optional<ColumnValueView> {
            ovx_token_t token = OVX_INVALID_TOKEN;
            for (const auto& field : fields_) if (std::strcmp(field.name, name) == 0) { token = field.token; break; }
            return columns.find(token);
        }, proxy, input);
    }
private:
    const NumericSnapshotRead* snapshot_;
    struct Field { const char* name; ovx_token_t token = OVX_INVALID_TOKEN; };
    Field fields_[7]{{"localMatrix"}, {"omni:fabric:localMatrix"}, {"omni:xform"},
        {"omni:fabric:worldMatrix"}, {"worldMatrix"}, {"omni:resetXformStack"}, {"omni:fabric:resetXformStack"}};
};
template<class Lookup, class Value>
Value matchingResetWorld(const Lookup& at, Value local, Value world) {
    if (!local || !world || local->ordinal != world->ordinal) return {};
    for (const auto matrix : {local, world}) {
        if (matrix->deleted || matrix->is_array ||
            matrix->semantic != OVSTAGE_SEMANTIC_MATRIX ||
            matrix->dtype.code != kDLFloat || matrix->dtype.bits != 64 ||
            matrix->dtype.lanes != 16 || columnBytes(*matrix).size() != 16 * sizeof(double))
            return {};
    }
    bool reset_found = false;
    for (const char* name : {"omni:resetXformStack", "omni:fabric:resetXformStack"}) {
        const auto reset = at(name);
        if (!reset) continue;
        const auto& flag = *reset;
        if (flag.deleted || flag.is_array || flag.semantic != OVSTAGE_SEMANTIC_NONE ||
            (flag.dtype.code != kDLBool && flag.dtype.code != kDLUInt) ||
            flag.dtype.bits != 8 || flag.dtype.lanes != 1 ||
            columnBytes(flag).size() != 1 || columnBytes(flag)[0] != 1)
            return {};
        reset_found = true;
    }
    if (!reset_found) return {};
    for (size_t component = 0; component < 16; ++component) {
        double a, b;
        std::memcpy(&a, columnBytes(*local).data() + component * sizeof(double), sizeof(a));
        std::memcpy(&b, columnBytes(*world).data() + component * sizeof(double), sizeof(b));
        if (!std::isfinite(a) || !std::isfinite(b) || a != b) return {};
    }
    return world;
}
template<class Input>
void decodeSnapshotTransform(const SceneReadContext& source, const std::string& path,
                             bool proxy, Input& input) {
    if (!source.hasSnapshot()) throw std::invalid_argument("Transform decoding requires acquired inputs");
    if (!source.numericSnapshot()) {
        const auto* columns = source.snapshotColumns(path);
        decodeTransformInput(path, [&](const char* name) -> const PulledColumn* {
            if (!source.hasCompleteSnapshot()) source.requireAcquired(path, name);
            if (!columns) return nullptr;
            const auto found = columns->find(name);
            return found == columns->end() ? nullptr : &found->second;
        }, proxy, input);
        return;
    }
    const auto bound = source.bindInstancePath(path, path);
    decodeTransformInput(path, [&](const char* name) {
        bound.requireAcquired(path, name);
        return bound.snapshotColumn(path, name);
    }, proxy, input);
}
} // namespace ovr::source
