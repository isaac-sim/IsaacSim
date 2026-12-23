// SPDX-License-Identifier: Apache-2.0
#include "context.h"
#include "display_properties.h"
#include "attribute_value.h"
#include <cmath>
#include <optional>

namespace ovr::provider::collection {
namespace {
std::optional<float> local_opacity(const ovr::source::SceneReadContext& context,
                                   const std::string& path, bool inherited) {
    constexpr const char* name = "primvars:displayOpacity";
    AttributeValue bytes;
    ovstage_attribute_semantic_t semantic{};
    DLDataType type{};
    if (bytes.read(context, path, name, &type, &semantic)) {
        const auto interpolation = read_str_attr(context, path,
            "primvars:displayOpacity:interpolation");
        const bool constant = interpolation.empty() || interpolation == "constant";
        // Topology-dependent primvars never propagate to descendants.
        if (!inherited || constant) {
            const auto invalid = [&](const char* reason) {
                return std::runtime_error(std::string(reason) + ": " + path + "." + name);
            };
            if (!constant && interpolation != "uniform" && interpolation != "vertex" &&
                interpolation != "varying" && interpolation != "faceVarying")
                throw invalid("Unknown display opacity interpolation");
            if (semantic != OVSTAGE_SEMANTIC_NONE || type.code != kDLFloat ||
                type.lanes != 1 || (type.bits != 32 && type.bits != 64) ||
                bytes.size() % (type.bits / 8))
                throw invalid("Malformed display opacity");
            if (bytes.empty()) return 1.f;
            const size_t count = bytes.size() / (type.bits / 8);
            const auto value = [&](size_t index) {
                if (index >= count) throw invalid("Display opacity index out of range");
                double result;
                if (type.bits == 32) {
                    float scalar;
                    std::memcpy(&scalar, bytes.data() + index * sizeof(float), sizeof(scalar));
                    result = scalar;
                } else {
                    std::memcpy(&result, bytes.data() + index * sizeof(double), sizeof(result));
                }
                if (!std::isfinite(result)) throw invalid("Nonfinite display opacity");
                return float(std::clamp(result, 0., 1.));
            };
            AttributeValue indices;
            DLDataType indexType{};
            ovstage_attribute_semantic_t indexSemantic{};
            const bool indexed = indices.read(context, path,
                "primvars:displayOpacity:indices", &indexType, &indexSemantic);
            if (indexed && (indexSemantic != OVSTAGE_SEMANTIC_NONE ||
                indexType.code != kDLInt || indexType.bits != 32 || indexType.lanes != 1 ||
                indices.empty() || indices.size() % sizeof(int32_t)))
                throw invalid("Malformed display opacity indices");
            const size_t elements = indexed ? indices.size() / sizeof(int32_t) : count;
            if (constant && elements != 1)
                throw invalid("Constant display opacity requires one element");
            const auto selected = [&](size_t element) {
                if (!indexed) return value(element);
                int32_t index;
                std::memcpy(&index, indices.data() + element * sizeof(index), sizeof(index));
                if (index < 0) throw invalid("Negative display opacity index");
                return value(size_t(index));
            };
            const float opacity = selected(0);
            // A uniform-valued vertex/face primvar is exactly representable
            // by the shared material. Do not take the first element of a
            // genuinely varying stream and silently lose its coverage.
            for (size_t i = 1; i < elements; ++i)
                if (selected(i) != opacity)
                    throw invalid("Varying display opacity requires vertex opacity support");
            return opacity;
        }
    }
    return std::nullopt;
}
} // namespace

float DisplayOpacityReader::read(const std::string& prim) {
    if (prim.empty() || prim == "/") return 1.f;
    if (const auto local = local_opacity(source_, prim, false)) return *local;

    std::string path = prim;
    std::vector<const void*> pending;
    float value = 1.f;
    for (;;) {
        const auto slash = path.rfind('/');
        if (slash == std::string::npos || slash == 0) break;
        path.resize(slash);
        const auto* columns = source_.snapshotRecordIdentity(path);
        if (columns) {
            const auto cached = inherited_.find(columns);
            if (cached != inherited_.end()) {
                value = cached->second;
                break;
            }
            pending.push_back(columns);
        }
        if (const auto local = local_opacity(source_, path, true)) {
            value = *local;
            break;
        }
    }
    // Commit only after ordinary reads and validation have succeeded. Absent
    // opinions and skipped nonconstant ancestors inherit the same resolved value.
    for (const auto* columns : pending) inherited_.emplace(columns, value);
    return value;
}

std::vector<ovr::source::SceneReadRequest> plan_display_properties(
        const std::vector<std::string>& paths, const ovr::source::NativeInstances& instances) {
    enum : uint8_t { Local = 1, Opacity = 2, AncestorsVisited = 4 };
    // One owned name per planning path. Backing-path coverage must not mark
    // logical ancestors visited: a later explicit request still walks them.
    std::unordered_map<std::string, uint8_t> domains;
    domains.reserve(paths.size());
    for (const auto& path : paths) {
        if (path.empty()) throw std::invalid_argument("Empty display acquisition path");
        const auto backing = instances.backing_path(path);
        domains[path] |= Local;
        domains[backing] |= Local;
        auto ancestor = path;
        while (ancestor != "/") {
            auto& flags = domains[ancestor];
            if (flags & AncestorsVisited) break;
            flags |= Opacity | AncestorsVisited;
            domains[ancestor == path ? backing : instances.backing_path(ancestor)] |= Opacity;
            const auto slash = ancestor.rfind('/');
            if (slash == std::string::npos || slash == 0) break;
            ancestor.resize(slash);
        }
    }
    std::vector<std::string> local, opacity;
    local.reserve(paths.size());
    opacity.reserve(domains.size());
    for (const auto& [path, flags] : domains) {
        if (flags & Local) local.push_back(path);
        if (flags & Opacity) opacity.push_back(path);
    }
    std::vector<ovr::source::SceneReadRequest> requests;
    requests.reserve(2);
    requests.push_back({std::move(local), {"primvars:displayColor", "doubleSided", "orientation"}});
    requests.push_back({std::move(opacity), {"primvars:displayOpacity",
        "primvars:displayOpacity:interpolation", "primvars:displayOpacity:indices"}});
    return requests;
}

std::optional<ovr::source::AcquiredSceneBatch> acquire_display_properties(
        ovstage_instance_t* stage, ovstage_ordinal_t ordinal,
        const std::vector<std::string>& paths, const ovr::source::NativeInstances& instances) {
    return ovr::source::acquireSceneBatches(stage, ordinal, plan_display_properties(paths, instances));
}

} // namespace ovr::provider::collection
