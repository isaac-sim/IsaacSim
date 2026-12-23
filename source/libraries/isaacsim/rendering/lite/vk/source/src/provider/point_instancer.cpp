// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.

// SPDX-License-Identifier: Apache-2.0
/* Public OVStage PointInstancer collection. Prototype geometry and material
 * data stay authoritative; placements retain only transforms and visibility. */

#include "ovgl_point_instancer.h"
#include "core/wall_profile.h"
#include "scene/selection_identity.h"
#include "scene/point_instance_bounds.h"
#include "source/point_instancer_context.h"
#include "source/point_instancer_data.h"
#include "source/point_instancer_update.h"
#include "source/point_instance_collection.h"
#include "source/snapshot_read_evidence.h"
#include <ovr/detail/instance_pose_source.h>

#include "public_stage_paths.h"
#include <ovx/path_dictionary/path_dictionary.h>
#include <ovx/types.h>

#ifdef OVGL_HAS_CUDA
#include <cuda_runtime.h>
#endif

#include <algorithm>
#include <bit>
#include <cerrno>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <limits>
#include <map>
#include <new>
#include <string>
#include <unordered_map>
#include <unordered_set>
#include <vector>

namespace {

thread_local std::string g_error;

using ReadStatus = ovr::source::SceneReadStatus;
using OwnedAttribute = std::shared_ptr<const ovr::source::SceneAttribute>;

// Topology decoding needs a scoped view while its evidence must retain the
// exact immutable allocation. Keep that owner beside the existing scoped read
// fallback without changing the generic SceneReadContext view/deep-copy APIs.
class HostAttribute : public ovr::source::SceneAttributeRead {
public:
    void retain(OwnedAttribute value) {
        retained_=std::move(value);
        static_cast<ovr::source::SceneAttributeView&>(*this)=retained_
            ? ovr::source::attributeView(*retained_):ovr::source::SceneAttributeView{};
    }
private:
    OwnedAttribute retained_;
};

using Orientation = ovr::source::PointOrientation;
using PointInstancer = ovr::source::PointInstancerData;

ovx_string_t to_ovx(const std::string& value) {
    ovx_string_t output{};
    output.ptr = value.c_str();
    output.length = value.size();
    return output;
}

// Record exactly the payload reads performed by the normal decoder. World
// matrices are excluded because retained refresh reads their current authority
// separately, including resolved ancestor/world overrides in SceneReadContext.
class PointRead : public ovr::source::SceneReadContext {
public:
    PointRead(const ovr::source::SceneReadContext& source,
              ovr::source::PointInstancerEvidence* evidence = nullptr,
              std::string_view primary = {})
        : SceneReadContext(source), evidence_(evidence), primary_(primary) {}
    PointRead(const ovr::source::SceneReadContext& source,
              ovr::source::SnapshotReadEvidence& property)
        : SceneReadContext(source), property_(&property) {}
    ReadStatus read(const std::string& path, const std::string& name,
                    HostAttribute& output, std::string& error,
                    size_t maximum_bytes) const {
        const bool raw=name!="omni:fabric:worldMatrix" && name!="worldMatrix";
        if(raw && hasSnapshot() && (evidence_ || property_)) {
            OwnedAttribute value;
            const auto status=readOwned(path,name,value,error,maximum_bytes);
            output.retain(std::move(value));
            return status;
        }
        output.retain({});
        const auto status = output.read(*this, path, name, error, maximum_bytes);
        if (raw) {
            if (evidence_) evidence_->record(primary_, path, name, status, output.view());
            if (property_) property_->record(path, name, status, output.view());
        }
        return status;
    }
    ReadStatus readOwned(const std::string& path,const std::string& name,
                         OwnedAttribute& output,std::string& error,
                         size_t maximum_bytes) const {
        ovr::source::SceneAttribute value;
        const auto status=SceneReadContext::readRetained(path,name,value,error,maximum_bytes);
        output=status==ReadStatus::Valid
            ? ovr::source::makeOwnedSceneAttribute(std::move(value)):nullptr;
        if (name!="omni:fabric:worldMatrix" && name!="worldMatrix") {
            if(evidence_) evidence_->recordShared(primary_,path,name,status,output);
            if(property_) property_->recordShared(path,name,status,output);
        }
        return status;
    }
private:
    ovr::source::PointInstancerEvidence* evidence_{};
    ovr::source::SnapshotReadEvidence* property_{};
    std::string_view primary_;
};

ReadStatus read_attribute(const PointRead& read_context,
                          const std::string& path, const std::string& name,
                          HostAttribute& output,
                          size_t maximum_bytes = std::numeric_limits<size_t>::max()) {
    const auto result = read_context.read(
        path, name, output, g_error, maximum_bytes);
    if (result == ReadStatus::Invalid &&
        g_error == path + "." + name + " exceeds attribute byte limit")
        g_error = "PointInstancer " + path + "." + name + " exceeds compact placement limit";
    return result;
}

ReadStatus read_attribute(const PointRead& read_context,
                          const std::string& path,const std::string& name,
                          OwnedAttribute& output,size_t maximum_bytes) {
    const auto result=read_context.readOwned(path,name,output,g_error,maximum_bytes);
    if(result==ReadStatus::Invalid &&
       g_error==path+"."+name+" exceeds attribute byte limit")
        g_error="PointInstancer "+path+"."+name+" exceeds compact placement limit";
    return result;
}

template <typename T>
ReadStatus read_array(
    const PointRead& read_context,
    const std::string& path,
    const char* name,
    uint8_t code,
    uint8_t bits,
    uint16_t lanes,
    std::vector<T>& output,
    size_t maximum_elements = std::numeric_limits<size_t>::max()) {
    HostAttribute value;
    output.clear();
    size_t maximum_bytes = std::numeric_limits<size_t>::max();
    if (maximum_elements != std::numeric_limits<size_t>::max()) {
        if (maximum_elements >
            std::numeric_limits<size_t>::max() / sizeof(T)) {
            g_error = "PointInstancer " + path + "." + name +
                      " input bound overflow";
            return ReadStatus::Invalid;
        }
        maximum_bytes = maximum_elements * sizeof(T);
    }
    const ReadStatus status = read_attribute(
        read_context, path, name, value, maximum_bytes);
    if (status != ReadStatus::Valid) return status;
    if (!value.is_array || value.dtype.code != code || value.dtype.bits != bits ||
        value.dtype.lanes != lanes || value.bytes.size() % sizeof(T) != 0) {
        g_error = "invalid PointInstancer attribute type at " + path + "." + name;
        return ReadStatus::Invalid;
    }
    output.resize(value.bytes.size() / sizeof(T));
    if (!output.empty()) {
        std::memcpy(output.data(), value.bytes.data(), value.bytes.size());
    }
    return ReadStatus::Valid;
}

std::vector<std::string> resolve_path_ids(
    ovstage_instance_t* stage, std::span<const uint8_t> bytes) {
    if (bytes.empty() || bytes.size() % sizeof(ovx_primpath_t) != 0) return {};
    std::vector<ovx_primpath_t> paths(bytes.size() / sizeof(ovx_primpath_t));
    std::memcpy(paths.data(), bytes.data(), bytes.size());
    if (std::find(paths.begin(), paths.end(), OVX_INVALID_PRIMPATH) != paths.end()) {
        return {};
    }
    path_dictionary_instance_t* dictionary = ovstage_get_path_dictionary(stage);
    if (!dictionary) return {};
    ovx_primpath_list_t list = OVX_INVALID_PRIMPATH_LIST;
    if (path_dictionary_create_path_list_from_paths(
            dictionary, paths.data(), paths.size(), &list).status != OVX_API_SUCCESS ||
        list == OVX_INVALID_PRIMPATH_LIST) {
        return {};
    }
    std::vector<std::string> output = ovr::source::resolve_path_list(dictionary, list);
    path_dictionary_release_path_list_reference(dictionary, list);
    return output.size() == paths.size() ? output : std::vector<std::string>{};
}

ReadStatus read_prototypes(
    const PointRead& read_context,
    const std::string& path,
    std::vector<std::string>& output, const char* attribute = "prototypes") {
    auto* stage = read_context.sourceStage();
    HostAttribute value;
    output.clear();
    const ReadStatus status = read_attribute(read_context, path, attribute, value);
    if (status != ReadStatus::Valid) return status;
    if (!value.is_array) {
        g_error = "PointInstancer prototypes is not an array at " + path;
        return ReadStatus::Invalid;
    }
    if (value.dtype.code == kDLUInt && value.dtype.bits == 8 &&
        value.dtype.lanes == 1) {
        size_t begin = 0;
        while (begin < value.bytes.size()) {
            size_t end = begin;
            while (end < value.bytes.size() && value.bytes[end] != 0) ++end;
            if (end == begin || end == value.bytes.size()) {
                g_error = "malformed PointInstancer prototype path at " + path;
                output.clear();
                return ReadStatus::Invalid;
            }
            output.emplace_back(
                reinterpret_cast<const char*>(value.bytes.data() + begin), end - begin);
            begin = end + 1;
        }
    } else if (value.dtype.code == kDLUInt && value.dtype.bits == 64 &&
               value.dtype.lanes == 1) {
        output = resolve_path_ids(stage, value.bytes);
        if (output.empty() && !value.bytes.empty()) {
            g_error = "unresolvable PointInstancer prototype paths at " + path;
            return ReadStatus::Invalid;
        }
    } else {
        g_error = "unsupported PointInstancer prototype storage at " + path;
        return ReadStatus::Invalid;
    }
    for (const std::string& target : output) {
        /* Relationship targets may legally be property paths, but prototypes
         * must target prims. Accepting "/Prim.attr" makes expansion find no
         * source mesh and can turn a malformed instancer into a blank success. */
        if (target.size() <= 1 || target.front() != '/' || target.back() == '/' ||
            target.find("//") != std::string::npos ||
            target.find_first_of(".[]{}") != std::string::npos) {
            g_error = "invalid PointInstancer prototype target at " + path;
            output.clear();
            return ReadStatus::Invalid;
        }
    }
    return ReadStatus::Valid;
}

void identity(double output[16]) {
    static const double value[16] = {
        1, 0, 0, 0,
        0, 1, 0, 0,
        0, 0, 1, 0,
        0, 0, 0, 1,
    };
    std::memcpy(output, value, sizeof(value));
}

void multiply(const double left[16], const double right[16], double output[16]) {
    double value[16]{};
    for (int row = 0; row < 4; ++row) {
        for (int column = 0; column < 4; ++column) {
            for (int k = 0; k < 4; ++k) {
                value[row * 4 + column] +=
                    left[row * 4 + k] * right[k * 4 + column];
            }
        }
    }
    std::memcpy(output, value, sizeof(value));
}

bool read_matrix(
    const PointRead& read_context,
    const std::string& path,
    const char* name,
    double output[16]) {
    identity(output);
    if (std::strcmp(name, "localMatrix") == 0) {
        // In 0.2 a changed authored authority can arrive without a refreshed
        // derived localMatrix in the range read. Use the same resolved local
        // authority as ordinary geometry, including world-authority backsolve.
        if (const auto* local = read_context.resolvedLocal(path)) {
            std::copy(local->begin(), local->end(), output);
            return true;
        }
    }
    HostAttribute value;
    ReadStatus status = ReadStatus::Missing;
    if (std::strcmp(name, "localMatrix") == 0)
        status = read_attribute(read_context, path, "omni:fabric:localMatrix", value, 16 * sizeof(double));
    if (status == ReadStatus::Missing)
        status = read_attribute(read_context, path, name, value, 16 * sizeof(double));
    if (status == ReadStatus::Missing) return true;
    if (status == ReadStatus::Invalid) return false;
    if (status != ReadStatus::Valid || value.is_array ||
        value.dtype.code != kDLFloat || value.dtype.bits != 64 ||
        value.dtype.lanes != 16 || value.element_count != 1 ||
        value.bytes.size() != 16 * sizeof(double)) {
        g_error = "invalid matrix type or shape at " + path + "." + name;
        return false;
    }
    std::memcpy(output, value.bytes.data(), value.bytes.size());
    if (!std::all_of(output, output + 16, [](double component) {
            return std::isfinite(component);
        })) {
        g_error = "non-finite matrix at " + path + "." + name;
        return false;
    }
    return true;
}

std::string parent_path(const std::string& path) {
    const size_t slash = path.rfind('/');
    return slash == std::string::npos || slash == 0 ? "/" : path.substr(0, slash);
}

bool same_or_descendant(const std::string& path, const std::string& root) {
    return path == root ||
           (path.size() > root.size() &&
            path.compare(0, root.size(), root) == 0 && path[root.size()] == '/');
}

std::string read_text(
    const PointRead& read_context,
    const std::string& path,
    const char* name) {
    auto* stage = read_context.sourceStage();
    HostAttribute value;
    /* purpose/visibility are tokens. Keep even malformed dormant metadata from
     * causing an unbounded allocation during the structural-prune pass. */
    constexpr size_t kMaximumTokenBytes = 4096;
    if (read_attribute(read_context, path, name, value,
                       kMaximumTokenBytes) != ReadStatus::Valid ||
        value.dtype.code != kDLUInt || value.bytes.empty()) {
        return {};
    }
    /* Official 0.1 (P1.3): TOKEN_ID columns carry interned u64 token ids. */
    if (value.dtype.bits == 64 && value.dtype.lanes == 1 &&
        value.bytes.size() >= 8) {
        uint64_t tok = 0;
        std::memcpy(&tok, value.bytes.data(), 8);
        path_dictionary_instance_t* dict = ovstage_get_path_dictionary(stage);
        ovx_string_t sv{};
        const ovx_token_t token{tok};
        if (dict && tok &&
            path_dictionary_get_strings_from_tokens(dict, &token, 1, &sv)
                    .status == OVX_API_SUCCESS &&
            sv.length)
            return std::string(sv.ptr, sv.length);
        return {};
    }
    if (value.dtype.bits != 8 || value.dtype.lanes != 1) return {};
    std::string output(
        reinterpret_cast<const char*>(value.bytes.data()), value.bytes.size());
    const size_t nul = output.find('\0');
    if (nul != std::string::npos) output.resize(nul);
    return output;
}

bool included_purpose(
    const PointRead& read_context,
    const std::string& prim) {
    for (std::string path = prim; path.size() > 1; path = parent_path(path)) {
        const std::string purpose = read_text(read_context, path, "purpose");
        if (purpose == "default" || purpose == "render") return true;
        if (purpose == "guide" || purpose == "proxy") return false;
    }
    return true;
}

bool included_visibility(
    const PointRead& read_context,
    const std::string& prim) {
    for (std::string path = prim; path.size() > 1; path = parent_path(path)) {
        if (read_text(read_context, path, "visibility") == "invisible") return false;
    }
    return true;
}

ReadStatus read_bool(
    const PointRead& read_context,
    const std::string& path,
    const char* name,
    bool& output) {
    output = false;
    HostAttribute value;
    const ReadStatus status = read_attribute(
        read_context, path, name, value, sizeof(uint64_t));
    if (status != ReadStatus::Valid) return status;
    if (value.is_array || value.dtype.code != kDLUInt ||
        value.dtype.bits != 8 || value.dtype.lanes != 1 ||
        value.element_count != 1 || value.bytes.size() != 1 ||
        value.bytes[0] > 1) {
        g_error = "invalid boolean type, shape, or value at " + path + "." + name;
        return ReadStatus::Invalid;
    }
    output = value.bytes[0] != 0;
    return ReadStatus::Valid;
}

float half_to_float(uint16_t half) {
    const uint32_t sign = static_cast<uint32_t>(half & 0x8000u) << 16;
    uint32_t exponent = (half >> 10) & 0x1fu;
    uint32_t mantissa = half & 0x03ffu;
    uint32_t bits = 0;
    if (exponent == 0) {
        if (mantissa == 0) {
            bits = sign;
        } else {
            exponent = 127u - 15u + 1u;
            while ((mantissa & 0x0400u) == 0) {
                mantissa <<= 1;
                --exponent;
            }
            bits = sign | (exponent << 23) | ((mantissa & 0x03ffu) << 13);
        }
    } else if (exponent == 0x1fu) {
        bits = sign | 0x7f800000u | (mantissa << 13);
    } else {
        bits = sign | ((exponent + 112u) << 23) | (mantissa << 13);
    }
    float output = 0.0f;
    std::memcpy(&output, &bits, sizeof(output));
    return output;
}

ReadStatus read_orientations(
    const PointRead& read_context,
    const std::string& path,
    const char* name,
    size_t count,
    size_t maximum_count,
    ovr::source::PointOrientationProperty& output,
    ovr::source::PointPoseReadPolicy policy) {
    OwnedAttribute owner;
    output={};
    if (maximum_count >
        std::numeric_limits<size_t>::max() / (4 * sizeof(float))) {
        g_error = "PointInstancer " + path + "." + name +
                  " input bound overflow";
        return ReadStatus::Invalid;
    }
    const ReadStatus status = read_attribute(
        read_context, path, name, owner,
        maximum_count * 4 * sizeof(float));
    if (status != ReadStatus::Valid) return status;
    const auto& value=*owner;
    if (!value.is_array || value.dtype.code != kDLFloat || value.dtype.lanes != 4 ||
        (value.dtype.bits != 16 && value.dtype.bits != 32)) {
        g_error = "invalid PointInstancer orientation storage at " + path;
        return ReadStatus::Invalid;
    }
    // A populated schema can expose an empty optional orientation array.
    // Leave output empty so the caller can fall back from orientationsf to
    // orientations, and ultimately use identity when both are absent/empty.
    if (value.bytes.empty()) {
        output=ovr::source::PointOrientationProperty(std::move(owner));
        return ReadStatus::Valid;
    }
    const size_t component_bytes = value.dtype.bits / 8;
    if (value.bytes.size() != count * 4 * component_bytes) {
        g_error = "PointInstancer orientation count mismatch at " + path;
        return ReadStatus::Invalid;
    }
    if(policy==ovr::source::PointPoseReadPolicy::RawGpu) {
        output=ovr::source::PointOrientationProperty(std::move(owner));
        return ReadStatus::Valid;
    }
    // Ordinary finite source components can stay in their packed format. Keep
    // the legacy eager conversion for unusual source arithmetic, nonfinite
    // values and f32 subnormals: conversion can raise source-time flags or
    // observe DAZ, and those resulting double values must remain frozen.
    // Resolve storage ownership once. The immutable owner remains live through
    // both scans; no per-component variant dispatch or shared lookup is needed.
    const auto bytes=value.bytes.view();
    bool decoded=!ovr::detail::instancePoseSourceSupported();
    ovr::PosePropertyAnalysis analysis;
    if(!decoded) {
        analysis=ovr::PosePropertyAnalysis::inspectOrientations(value.bytes.sharedOwner(),
            value.dtype.bits==16?ovr::PoseOrientationView::Storage::Half:ovr::PoseOrientationView::Storage::Float);
        decoded=!analysis.canRetainNativeOrientation();
    }
    if(!decoded) {
        output=ovr::source::PointOrientationProperty(std::move(owner),{},std::move(analysis));
        return ReadStatus::Valid;
    }
    auto expanded=std::make_shared<std::vector<Orientation>>(count);
    for (size_t index = 0; index < count; ++index) {
        if (value.dtype.bits == 16) {
            uint16_t q[4];
            std::memcpy(q, bytes.data() + index * sizeof(q), sizeof(q));
            (*expanded)[index] = {
                half_to_float(q[0]), half_to_float(q[1]),
                half_to_float(q[2]), half_to_float(q[3])
            };
        } else {
            float q[4];
            std::memcpy(q, bytes.data() + index * sizeof(q), sizeof(q));
            (*expanded)[index] = { q[0], q[1], q[2], q[3] };
        }
    }
    output=ovr::source::PointOrientationProperty(std::move(owner),std::move(expanded));
    return ReadStatus::Valid;
}

// The initial decoder and property-only refresh share schema, cardinality and
// value checks. Missing/empty scales and orientations remain optional; missing
// positions are legal only when the instancer has no authored rows.
ReadStatus read_pose_vector(const PointRead& source,const std::string& path,
                           const char* name,size_t count,bool required,
                           ovr::source::PointFloatProperty& output,
                           ovr::source::PointPoseReadPolicy policy) {
    output={};
    if (count > std::numeric_limits<size_t>::max()/3) {
        g_error = "PointInstancer " + path + " instance component count overflow";
        return ReadStatus::Invalid;
    }
    if(count>std::numeric_limits<size_t>::max()/(3*sizeof(float))) {
        g_error="PointInstancer "+path+"."+name+" input bound overflow";
        return ReadStatus::Invalid;
    }
    OwnedAttribute owner;
    const auto status=read_attribute(source,path,name,owner,count*3*sizeof(float));
    if (status==ReadStatus::Invalid) return status;
    if(status==ReadStatus::Valid) {
        const auto& value=*owner;
        if(!value.is_array || value.dtype.code!=kDLFloat || value.dtype.bits!=32 ||
           value.dtype.lanes!=3 || value.bytes.size()%sizeof(float)) {
            g_error="invalid PointInstancer attribute type at "+path+"."+name;
            return ReadStatus::Invalid;
        }
        output=ovr::source::PointFloatProperty(owner);
    }
    const bool cardinality=required ? output.size()==count*3
        : output.empty() || output.size()==count*3;
    bool finite=true;
    ovr::PosePropertyAnalysis analysis;
    if(owner && policy==ovr::source::PointPoseReadPolicy::Validated) {
        try { analysis=ovr::PosePropertyAnalysis::analyzeFloats(owner->bytes.sharedOwner()); }
        catch(const std::invalid_argument&) { finite=false; }
    }
    if ((required && count && status!=ReadStatus::Valid) || !cardinality || !finite) {
        g_error = "malformed PointInstancer topology or attribute contract at " + path;
        return ReadStatus::Invalid;
    }
    if(owner) output=ovr::source::PointFloatProperty(std::move(owner),std::move(analysis));
    return status;
}

ReadStatus read_pose_orientation(const PointRead& source,const std::string& path,
                                size_t count,ovr::source::PointOrientationProperty& output,
                                ovr::source::PointPoseReadPolicy policy) {
    auto status=read_orientations(source,path,"orientationsf",count,count,output,policy);
    if (status==ReadStatus::Missing || (status==ReadStatus::Valid && output.empty()))
        status=read_orientations(source,path,"orientations",count,count,output,policy);
    return status;
}

bool instance_limit(size_t& output) {
    const char* text = std::getenv("OVGL_MAX_CPU_POINT_INSTANCES");
    if (!text) {
        output = OVGL_POINT_INSTANCER_DEFAULT_CPU_LIMIT;
        return true;
    }
    const auto invalid = [&]() {
        g_error = "invalid OVGL_MAX_CPU_POINT_INSTANCES; expected a decimal "
                  "integer in [1, " +
                  std::to_string(OVGL_POINT_INSTANCER_ABSOLUTE_CPU_LIMIT) + "]";
        return false;
    };
    if (!*text) return invalid();
    for (const unsigned char* cursor =
             reinterpret_cast<const unsigned char*>(text);
         *cursor; ++cursor) {
        /* strtoull accepts signs and leading whitespace.  Neither belongs in
         * this security boundary: accept only the canonical decimal grammar. */
        if (*cursor < '0' || *cursor > '9') return invalid();
    }
    errno = 0;
    char* end = nullptr;
    const unsigned long long parsed = std::strtoull(text, &end, 10);
    if (errno == ERANGE || !end || *end != '\0' || parsed == 0 ||
        parsed > OVGL_POINT_INSTANCER_ABSOLUTE_CPU_LIMIT) {
        return invalid();
    }
    output = static_cast<size_t>(parsed);
    return true;
}

void initialize_instancer(
    const PointRead& read_context,
    const std::string& path,
    PointInstancer& output) {
    output = PointInstancer{};
    output.path = path;
    identity(output.world);
    output.included = included_purpose(read_context, path) &&
                      included_visibility(read_context, path);
}

bool read_prototype_indices(
    const PointRead& read_context, PointInstancer& instancer) {
    for (size_t i = 0; i < instancer.prototypes.size(); ++i) {
        if (i > static_cast<size_t>(std::numeric_limits<int32_t>::max())) return false;
        int32_t index = static_cast<int32_t>(i);
        const std::string& target = instancer.prototypes[i];
        std::vector<std::string> owners;
        const ReadStatus owner = read_prototypes(read_context, target, owners, "_instancerPath");
        if (owner == ReadStatus::Invalid) return false;
        if (owner == ReadStatus::Valid && owners.size() == 1 && owners[0] == instancer.path) {
            HostAttribute value;
            if (read_attribute(read_context, target, "_protoIndex", value, sizeof(index)) != ReadStatus::Valid ||
                value.is_array || value.dtype.code != kDLInt || value.dtype.bits != 32 ||
                value.dtype.lanes != 1 || value.bytes.size() != sizeof(index)) {
                g_error = "invalid populated prototype index at " + target;
                return false;
            }
            std::memcpy(&index, value.bytes.data(), sizeof(index));
            if (index < 0) {
                g_error = "negative populated prototype index at " + target;
                return false;
            }
        }
        instancer.prototype_indices.push_back(index);
        instancer.valid_prototype_indices.insert(index);
    }
    return true;
}

bool read_instancer_payload(
    const PointRead& read_context,
    PointInstancer& output,
    size_t& remaining_instances,
    ovr::source::PointPoseReadPolicy policy=ovr::source::PointPoseReadPolicy::Validated) {
    const std::string& path = output.path;

    const ReadStatus indices = read_array<int32_t>(
        read_context, path, "protoIndices", kDLInt, 32, 1,
        output.proto_indices, remaining_instances);
    if (indices == ReadStatus::Invalid) return false;
    const size_t count = output.proto_indices.size();
    if (count > remaining_instances) {
        g_error = "PointInstancer " + path + " exceeds compact placement limit";
        return false;
    }
    remaining_instances -= count;
    if (count > std::numeric_limits<size_t>::max() / 3) {
        g_error = "PointInstancer " + path + " instance component count overflow";
        return false;
    }

    /* Read the bounded cardinality column first. An over-limit instancer must
     * fail before relationship resolution, bulk value copies, or matrix
     * decoding can consume additional memory. */
    const ReadStatus targets = read_prototypes(
        read_context, path, output.prototypes);
    if (targets == ReadStatus::Valid && !read_prototype_indices(read_context, output))
        return false;
    const ReadStatus positions = read_pose_vector(read_context,path,"positions",count,true,output.positions,policy);
    const ReadStatus scales = read_pose_vector(read_context,path,"scales",count,false,output.scales,policy);
    const ReadStatus orientations = read_pose_orientation(read_context,path,count,output.orientations,policy);

    const ReadStatus ids = read_array<int64_t>(
        read_context, path, "ids", kDLInt, 64, 1, output.ids, count);
    std::vector<int64_t> invisible;
    const ReadStatus invisible_status = read_array<int64_t>(
        read_context, path, "invisibleIds", kDLInt, 64, 1, invisible,
        count);
    std::vector<int64_t> inactive;
    const ReadStatus inactive_status = read_array<int64_t>(
        read_context, path, "inactiveIds", kDLInt, 64, 1, inactive,
        count);
    output.masked_ids.insert(invisible.begin(), invisible.end());
    output.masked_ids.insert(inactive.begin(), inactive.end());

    if (!read_matrix(read_context, path, "omni:fabric:worldMatrix", output.world))
        return false;

    const bool empty = count == 0;
    if (empty &&
        (positions == ReadStatus::Invalid || scales == ReadStatus::Invalid ||
         orientations == ReadStatus::Invalid || ids == ReadStatus::Invalid ||
         invisible_status == ReadStatus::Invalid ||
         inactive_status == ReadStatus::Invalid)) {
        g_error = "malformed PointInstancer topology or attribute contract at " + path;
        return false;
    }
    const bool empty_payload_is_consistent =
        !empty || (output.positions.empty() && output.scales.empty() &&
                   output.orientations.empty() && output.ids.empty());
    const bool valid =
        indices != ReadStatus::Invalid && positions != ReadStatus::Invalid &&
        targets != ReadStatus::Invalid && scales != ReadStatus::Invalid &&
        orientations != ReadStatus::Invalid && ids != ReadStatus::Invalid &&
        invisible_status != ReadStatus::Invalid &&
        inactive_status != ReadStatus::Invalid &&
        empty_payload_is_consistent &&
        (empty || (indices == ReadStatus::Valid && targets == ReadStatus::Valid &&
                   positions == ReadStatus::Valid && !output.prototypes.empty())) &&
        (empty || output.positions.size() == count * 3) &&
        (output.scales.empty() || output.scales.size() == count * 3) &&
        (output.orientations.empty() || output.orientations.size() == count) &&
        (output.ids.empty() || output.ids.size() == count) &&
        std::all_of(
            output.proto_indices.begin(), output.proto_indices.end(),
            [&](int32_t index) {
                return index >= 0 && output.valid_prototype_indices.count(index) != 0;
            });
    if (!valid) {
        if (g_error.empty()) {
            g_error = "malformed PointInstancer topology or attribute contract at " + path;
        }
        return false;
    }
    return true;
}

bool collect_instancer_paths(
    const PointRead& read_context,
    std::vector<std::string>& output) {
    // The collection snapshot already owns complete type membership. Reuse
    // its index instead of enumerating the same population through live reads.
    if (read_context.snapshotSchemaPaths("PointInstancer", output)) return true;
    auto* stage = read_context.sourceStage();
    const auto ordinal = read_context.readOrdinal();
    const char* schema = "PointInstancer";
    ovx_string_t schema_value{};
    schema_value.ptr = schema;
    schema_value.length = std::strlen(schema);
    ovstage_predicate_t predicate{};
    predicate.attribute.string.ptr = "usd-prim-type";
    predicate.attribute.string.length = std::strlen("usd-prim-type");
    predicate.op = OVSTAGE_FILTER_OP_IN;
    predicate.values = &schema_value;
    predicate.value_count = 1;
    ovstage_filter_t filter{};
    filter.predicates = &predicate;
    filter.count = 1;
    ovstage_query_handle_t query = OVSTAGE_INVALID_QUERY_HANDLE;
    if (ovr::source::complete_operation(stage, ovstage_query(stage, &filter, nullptr, 0, &query)) != OVSTAGE_OK ||
        query == OVSTAGE_INVALID_QUERY_HANDLE) {
        if (query != OVSTAGE_INVALID_QUERY_HANDLE) ovr::source::release_query(stage, query);
        g_error = "query(PointInstancer) failed";
        return false;
    }
    ovstage_query_result_t result{};
    const ovstage_api_status_t fetch = ovstage_fetch_query_result(
        stage, query, OVSTAGE_TIMEOUT_INFINITE, &result);
    if (fetch != OVSTAGE_OK) {
        ovr::source::release_query(stage, query);
        g_error = "fetch_query_result(PointInstancer) failed";
        return false;
    }
    ovr::source::QueryPaths matched = ovr::source::resolve_query_paths(
        stage, query, result.attributes, result.attribute_count, ordinal);
    const bool complete = matched.resolve_ok
                       && matched.paths.size() == result.total_prim_count;
    if (complete) output = std::move(matched.paths);
    ovstage_release_query_result(stage, &result);
    ovr::source::release_query(stage, query);
    if (!complete) {
        output.clear();
        g_error = "incomplete query path enumeration(PointInstancer)";
        return false;
    }
    std::sort(output.begin(), output.end());
    return true;
}

bool prototype_relative_transform(
    const PointRead& read_context,
    const std::string& root,
    const std::string& source,
    double output[16]) {
    if (!same_or_descendant(source, root)) return false;
    identity(output);
    for (std::string path = source;; path = parent_path(path)) {
        double local[16];
        double composed[16];
        if (!read_matrix(read_context, path, "localMatrix", local)) return false;
        multiply(output, local, composed);
        std::memcpy(output, composed, sizeof(composed));
        bool reset_xform_stack = false;
        const ReadStatus reset = read_bool(
            read_context, path, "resetXformStack", reset_xform_stack);
        if (reset == ReadStatus::Invalid) return false;
        if ((reset == ReadStatus::Valid && reset_xform_stack) || path == root) {
            return true;
        }
        const std::string parent = parent_path(path);
        if (parent == path || !same_or_descendant(parent, root)) return false;
    }
}

bool instance_pose_fields(const ovr::source::PointInstancerPoseView& data,
                         uint32_t prototype,size_t index,ovr::detail::InstancePose& pose) {
    pose.prototype=prototype;
    for (size_t axis=0;axis<3;++axis) {
        pose.position[axis]=data.positions[index*3+axis];
        if (!data.scales.empty()) pose.scale[axis]=data.scales[index*3+axis];
        if (!std::isfinite(pose.position[axis]) || !std::isfinite(pose.scale[axis])) return false;
    }
    pose.flags=data.orientations.empty()?0:ovr::detail::InstancePose::HasOrientation;
    return true;
}

void repair_orientation_zero_signs(const Orientation& authored,std::array<double,4>& normalized) {
    if (authored.x==0) normalized[0]=authored.x;
    if (authored.y==0) normalized[1]=authored.y;
    if (authored.z==0) normalized[2]=authored.z;
    if (authored.w==0) normalized[3]=authored.w;
}

void repair_orientation_zero_signs(const ovr::PoseOrientationView& source,size_t index,
                                   std::array<double,4>& normalized) {
    // A reused native payload only needs its zero signs, not four widened
    // components. Do not classify subnormals as zero. Double fallback retains
    // the original comparisons, including their caller arithmetic semantics.
    if (source.storage()==ovr::PoseOrientationView::Storage::Half) {
        uint16_t bits[4];std::memcpy(bits,source.bytes().data()+index*sizeof(bits),sizeof(bits));
        for(size_t c=0;c<4;++c)
            if((bits[c]&0x7fffu)==0)
                normalized[c]=std::bit_cast<double>(uint64_t(bits[c]&0x8000u)<<48);
    } else if (source.storage()==ovr::PoseOrientationView::Storage::Float) {
        uint32_t bits[4];std::memcpy(bits,source.bytes().data()+index*sizeof(bits),sizeof(bits));
        for(size_t c=0;c<4;++c)
            if((bits[c]&0x7fffffffu)==0)
                normalized[c]=std::bit_cast<double>(uint64_t(bits[c]&0x80000000u)<<32);
    } else repair_orientation_zero_signs(source[index],normalized);
}

bool instance_local_transform(
    const ovr::source::PointInstancerPoseView& instancer,
    const double relative[16],
    size_t index,
    double output[16]) {
    ovr::detail::InstancePose pose;
    return ovr::source::pointInstancePose(instancer,0,index,pose) &&
        ovr::detail::composeInstancePose(std::span<const double,16>(relative,16),pose,
                                        std::span<double,16>(output,16));
}

bool instance_world_transform(const PointInstancer& instancer,
                              const double relative[16], size_t index,
                              double output[16]) {
    double local[16];
    if (!instance_local_transform(ovr::source::pointInstancerPoseView(instancer), relative, index, local)) return false;
    multiply(local, instancer.world, output);
    return std::all_of(output, output + 16,
                       [](double value) { return std::isfinite(value); });
}

bool instance_is_visible(const PointInstancer& instancer, size_t index) {
    const int64_t id = index < instancer.ids.size()
        ? instancer.ids[index]
        : static_cast<int64_t>(index);
    return instancer.masked_ids.find(id) == instancer.masked_ids.end();
}

int expand_impl(
    const PointRead& read_context, Scene* scene,
    std::vector<ovr::scene::SelectionIdentity>* identities) {
    ovr::detail::WallProfile profile("point-instance-collection", read_context.readOrdinal());
    auto* stage = read_context.sourceStage();
    if (!stage || !scene || (scene->nmeshes > 0 && !scene->meshes)) {
        g_error = "invalid PointInstancer expansion argument";
        return 0;
    }
    if (identities) {
        identities->clear();
        identities->reserve(scene->nmeshes);
        for (int i = 0; i < scene->nmeshes; ++i)
            identities->push_back({scene->meshes[i].path ? scene->meshes[i].path : ""});
    }
    std::vector<std::string> paths;
    if (!collect_instancer_paths(read_context, paths)) return 0;
    if (paths.empty()) return 1;
    // Selection-aware renderer collection can retain the already interpreted
    // values for its first normal refresh. This publishes no factor source to
    // the initial render and leaves generic snapshot-only collectors unchanged.
    auto collection=identities ? std::make_unique<ovr::source::PointInstanceCollection>() : nullptr;
    if (collection) {
        collection->source=stage;
        if (ovr::detail::instancePoseSourceSupported())
            collection->storage=ovr::InstanceFactors::LocalStorage::Poses;
    }
    std::vector<ovr::source::PointInstancerEvidence> evidence;
    if (collection) evidence.reserve(paths.size());

    std::vector<PointInstancer> instancers;
    instancers.reserve(paths.size());
    for (const std::string& path : paths) {
        PointInstancer instancer;
        initialize_instancer(read_context, path, instancer);
        instancers.push_back(std::move(instancer));
    }

    /* A PointInstancer is a structural traversal boundary. Even an explicitly
     * render-purpose descendant cannot restart traversal below an excluded
     * ancestor instancer: USD imaging would already have pruned that subtree.
     * Fold this structural exclusion into the descendant before applying the
     * nested-instancer checks or independently expanding each record. */
    for (size_t inner = 0; inner < paths.size(); ++inner) {
        for (size_t outer = 0; outer < paths.size(); ++outer) {
            if (outer != inner && !instancers[outer].included &&
                same_or_descendant(paths[inner], paths[outer])) {
                instancers[inner].included = false;
                break;
            }
        }
    }

    /* Point placements reference ordinary prototype meshes. Treating an included
     * nested PointInstancer as an ordinary prototype would silently discard
     * its placements while producing plausible geometry. Excluded hierarchies
     * are pruned instead: visibility/purpose must be able to hide unsupported
     * content without tripping its expansion limits or structure checks. */
    for (size_t outer = 0; outer < paths.size(); ++outer) {
        for (size_t inner = 0; inner < paths.size(); ++inner) {
            if (outer != inner && instancers[outer].included &&
                instancers[inner].included &&
                same_or_descendant(paths[inner], paths[outer])) {
                g_error = "nested PointInstancer is unsupported: " + paths[inner] +
                          " below " + paths[outer];
                return 0;
            }
        }
    }

    /* Visibility/purpose exclusion is a structural prune, not merely a draw
     * mask. Read no relationship/array/matrix payload until ancestor exclusion
     * has propagated: hidden instancers may contain malformed, non-finite, or
     * intentionally huge dormant data without consuming the placement
     * budget or failing an otherwise valid frame. */
    const bool has_included_instancer = std::any_of(
        instancers.begin(), instancers.end(),
        [](const PointInstancer& instancer) { return instancer.included; });
    size_t maximum = OVGL_POINT_INSTANCER_DEFAULT_CPU_LIMIT;
    if (has_included_instancer && !instance_limit(maximum)) return 0;
    size_t remaining_instances = maximum;
    profile.mark("discovery");

    for (PointInstancer& instancer : instancers) {
        if (collection) evidence.emplace_back(read_context);
        const PointRead payload(read_context,collection?&evidence.back():nullptr,instancer.path);
        if (instancer.included &&
            !read_instancer_payload(
                payload, instancer, remaining_instances)) {
            return 0;
        }
        if (collection) evidence.back().seal();
    }

    for (const PointInstancer& instancer : instancers) {
        if (!instancer.included) continue;
        for (const std::string& root : instancer.prototypes) {
            for (size_t candidate = 0; candidate < paths.size(); ++candidate) {
                if (instancers[candidate].included &&
                    same_or_descendant(paths[candidate], root)) {
                    g_error = "PointInstancer prototype hierarchy contains a "
                              "PointInstancer: " + root;
                    return 0;
                }
            }
        }
    }
    profile.mark("decode");

    const int base_count = scene->nmeshes;
    std::vector<ScenePointInstance> additions;
    std::unordered_set<int> internal_prototypes;

    // Count the exact expansion from decoded values before allocating the
    // large placement/local arrays. Authored prototype IDs can be sparse or
    // shared by multiple targets, so count by ID and apply each target's mesh
    // matches separately. Excluded instancers still require no payload reads.
    std::vector<std::vector<size_t>> targetRows(collection ? instancers.size() : 0);
    size_t placementCount = 0, groupCount = 0, parentCount = 0;
    bool capacityFits = true;
    for (size_t instancerIndex = 0; instancerIndex < instancers.size(); ++instancerIndex) {
        const auto& instancer = instancers[instancerIndex];
        if (!instancer.included) continue;
        std::unordered_map<int32_t, size_t> occurrences;
        occurrences.reserve(instancer.valid_prototype_indices.size());
        for (int32_t index : instancer.proto_indices) ++occurrences[index];
        if (collection) targetRows[instancerIndex].reserve(instancer.prototypes.size());
        bool hasPlacements = false;
        for (size_t target = 0; target < instancer.prototypes.size(); ++target) {
            const auto found = occurrences.find(instancer.prototype_indices[target]);
            const size_t rows = found == occurrences.end() ? 0 : found->second;
            if (collection) targetRows[instancerIndex].push_back(rows);
            if (!rows) continue;
            for (int mesh = 0; mesh < base_count; ++mesh) {
                const char* path = scene->meshes[mesh].path;
                if (!path || !same_or_descendant(path, instancer.prototypes[target])) continue;
                hasPlacements = true;
                if (capacityFits && rows <= maximum - placementCount) {
                    placementCount += rows;
                    ++groupCount;
                } else {
                    // Keep the existing expansion's validation/error order
                    // for invalid oversized scenes; do not reserve for them.
                    capacityFits = false;
                }
            }
        }
        if (hasPlacements) ++parentCount;
    }
    std::vector<size_t> collectedInstancers;
    if (capacityFits && placementCount <= std::numeric_limits<uint32_t>::max() - size_t(base_count)) {
        additions.reserve(placementCount);
        if (identities) identities->reserve(size_t(base_count) + placementCount);
        if (collection) {
            if (collection->storage==ovr::InstanceFactors::LocalStorage::Poses)
                collection->poses.reserve(placementCount);
            else collection->locals.reserve(placementCount);
            collection->bindings.reserve(placementCount);
            collection->groups.reserve(groupCount);
            collectedInstancers.reserve(parentCount);
        }
    }

    /* USD imaging traversals prune every descendant of a PointInstancer, not
     * only the relationship targets that happen to receive an instance. Mark
     * those source meshes before filtering visibility or instance count so an
     * invisible/empty instancer cannot leak its prototype hierarchy. */
    for (const PointInstancer& instancer : instancers) {
        for (int mesh_index = 0; mesh_index < base_count; ++mesh_index) {
            const SceneMesh& source = scene->meshes[mesh_index];
            if (source.path &&
                same_or_descendant(source.path, instancer.path)) {
                internal_prototypes.insert(mesh_index);
            }
        }
    }
    profile.mark("allocation-plan");

    for (size_t instancerIndex=0;instancerIndex<instancers.size();++instancerIndex) {
        const auto& instancer=instancers[instancerIndex];
        if (!instancer.included) continue;
        size_t collectedParent=std::numeric_limits<size_t>::max();
        for (size_t target_index = 0;
             target_index < instancer.prototypes.size(); ++target_index) {
            const std::string& root = instancer.prototypes[target_index];
            for (int mesh_index = 0; mesh_index < base_count; ++mesh_index) {
                const SceneMesh& source = scene->meshes[mesh_index];
                if (!source.path || !same_or_descendant(source.path, root)) continue;
                double relative[16];
                if (!prototype_relative_transform(read_context, root, source.path, relative)) return 0;
                size_t collectedGroup=std::numeric_limits<size_t>::max();
                for (size_t instance_index = 0;
                     instance_index < instancer.proto_indices.size(); ++instance_index) {
                    if (instancer.proto_indices[instance_index] !=
                        instancer.prototype_indices[target_index]) {
                        continue;
                    }
                    if (additions.size() >= maximum) {
                        g_error = "PointInstancer exceeds compact placement limit";
                        return 0;
                    }
                    ScenePointInstance placement{};
                    placement.prototype_mesh = uint32_t(mesh_index);
                    placement.visible = source.visible && instance_is_visible(instancer, instance_index);
                    ovr::InstanceFactors::Transform local;
                    ovr::InstanceFactors::Pose pose;
                    const bool typed=collection && collection->storage==ovr::InstanceFactors::LocalStorage::Poses;
                    const auto prototype=typed?uint32_t(collectedGroup==std::numeric_limits<size_t>::max()
                        ?collection->groups.size():collectedGroup):0;
                    const bool transformed=typed
                        ? ovr::source::pointInstancePose(instancer,prototype,instance_index,pose) &&
                          ovr::detail::composeInstancePose(std::span<const double,16>(relative,16),pose,local) &&
                          ovr::source::pointInstanceWorldTransform(local.data(),instancer.world,placement.world_xform)
                        : collection ? instance_local_transform(ovr::source::pointInstancerPoseView(instancer),relative,instance_index,local.data()) &&
                          ovr::source::pointInstanceWorldTransform(local.data(),instancer.world,placement.world_xform)
                        : instance_world_transform(instancer,relative,instance_index,placement.world_xform);
                    if (!transformed) {
                        g_error = "failed to compose PointInstancer transform for " + instancer.path;
                        return 0;
                    }
                    if (collection) {
                        if (collectedParent==std::numeric_limits<size_t>::max()) {
                            collectedParent=collectedInstancers.size();
                            collectedInstancers.push_back(instancerIndex);
                        }
                        if (collectedGroup==std::numeric_limits<size_t>::max()) {
                            collectedGroup=collection->groups.size();
                            ovr::source::PointInstanceCollection::Group group;
                            group.instancer=collectedParent;group.target=target_index;
                            group.localFirst=uint32_t(collection->localCount());group.mesh=source.path;
                            std::copy_n(relative,16,group.relative.begin());
                            group.rows.reserve(targetRows[instancerIndex][target_index]);
                            collection->groups.push_back(std::move(group));
                        }
                        auto& group=collection->groups[collectedGroup];
                        group.rows.push_back({uint32_t(instance_index),uint32_t(additions.size())});
                        collection->bindings.push_back({uint32_t(collectedParent),uint32_t(collection->localCount())});
                        if (typed) {
                            ovr::source::includePointInstancePose(group,pose);
                            collection->poses.push_back(pose);
                        } else {
                            group.localExponent=std::max(group.localExponent,
                                ovr::source::pointInstanceFactorExponent(local));
                            collection->locals.push_back(local);
                        }
                    }
                    if (identities) {
                        const int64_t id = instancer.ids.empty()
                            ? int64_t(instance_index) : instancer.ids[instance_index];
                        identities->push_back({instancer.path, id, uint32_t(instance_index), true});
                    }
                    additions.push_back(placement);
                }
            }
        }
    }
    if (additions.size() > std::numeric_limits<uint32_t>::max() - size_t(base_count)) {
        g_error = "PointInstancer selection identity range exhausted";
        return 0;
    }
    if (!additions.empty()) {
        scene->point_instances = static_cast<ScenePointInstance*>(
            std::malloc(additions.size() * sizeof(ScenePointInstance)));
        if (!scene->point_instances) {
            g_error = "allocating PointInstancer placements failed";
            return 0;
        }
        std::memcpy(scene->point_instances, additions.data(), additions.size() * sizeof(ScenePointInstance));
    }
    scene->npoint_instances = uint32_t(additions.size());
    profile.mark("placement-expansion-store");

    for (int index : internal_prototypes) {
        scene->meshes[index].is_proto_only = 1;
        scene->meshes[index].visible = 0;
    }
    ovr_refresh_point_instance_bounds(*scene);
    profile.mark("bounds");
    if (collection && !additions.empty()) {
        if (collection->storage==ovr::InstanceFactors::LocalStorage::Poses)
            for (auto& group:collection->groups)
                group.localExponent=ovr::source::pointInstanceGroupExponent(group,group.relative);
        collection->inputs.reserve(collectedInstancers.size());
        collection->evidence.reserve(collectedInstancers.size());
        for (size_t index:collectedInstancers) {
            collection->inputs.push_back(std::move(instancers[index]));
            collection->evidence.push_back(std::move(evidence[index]));
        }
        ovr::source::retainPointInstanceCollection(*scene,std::move(collection));
    }
    profile.mark("seed-retention");
    return 1;
}

} // namespace

namespace ovr::source {
bool pointInstanceLimit(size_t& remaining) { return instance_limit(remaining); }
bool readPointInstancer(const SceneReadContext& source, const std::string& path,
                        PointInstancerData& output, size_t& remaining,
                        PointInstancerEvidence* evidence, PointPoseReadPolicy policy) {
    g_error.clear();
    output = PointInstancerData{};
    output.path = path;
    return read_instancer_payload(PointRead(source, evidence, path), output, remaining,policy);
}
bool readPointInstancerPoseUpdate(const SceneReadContext& source,const PointInstancerData& base,
    const PointInstancerEvidence& evidence,PointInstancerUpdate& output,size_t& remaining,
    PointPoseReadPolicy policy) {
    g_error.clear();
    const size_t count=base.proto_indices.size();
    if (count>remaining) {
        g_error="Retained PointInstancer exceeds compact placement limit";
        return false;
    }
    if (count>std::numeric_limits<size_t>::max()/3) {
        g_error="PointInstancer "+base.path+" instance component count overflow";
        return false;
    }
    PointInstancerUpdate next;
    const auto matches=[&](const SnapshotReadEvidence& value) {
        return policy==PointPoseReadPolicy::RawGpu?value.matchesIdentity(source):value.matches(source);
    };
    if (!matches(evidence.positions)) {
        next.positions.emplace();next.positionsEvidence.emplace(source);
        if (read_pose_vector(PointRead(source,*next.positionsEvidence),base.path,"positions",count,true,
                             *next.positions,policy)==ReadStatus::Invalid) return false;
        next.positionsEvidence->seal();
    }
    if (!matches(evidence.scales)) {
        next.scales.emplace();next.scalesEvidence.emplace(source);
        if (read_pose_vector(PointRead(source,*next.scalesEvidence),base.path,"scales",count,false,
                             *next.scales,policy)==ReadStatus::Invalid) return false;
        next.scalesEvidence->seal();
    }
    if (!matches(evidence.orientation)) {
        next.orientations.emplace();next.orientationEvidence.emplace(source);
        if (read_pose_orientation(PointRead(source,*next.orientationEvidence),base.path,count,
                                  *next.orientations,policy)==ReadStatus::Invalid) return false;
        next.orientationEvidence->seal();
    }
    if (!read_matrix(source,base.path,"omni:fabric:worldMatrix",next.world.data())) return false;
    output=std::move(next);remaining-=count;
    return true;
}
bool pointInstancerWorld(const SceneReadContext& source, const std::string& path,
                         double output[16]) {
    g_error.clear();
    return read_matrix(source, path, "omni:fabric:worldMatrix", output);
}
bool pointPrototypeTransform(const SceneReadContext& source, const std::string& root,
                             const std::string& mesh, double output[16]) {
    return prototype_relative_transform(source, root, mesh, output);
}
bool pointInstanceTransform(const PointInstancerData& data, const double relative[16],
                           size_t index, double output[16]) {
    return instance_world_transform(data, relative, index, output);
}
bool pointInstanceLocalTransform(const PointInstancerData& data, const double relative[16],
                                size_t index, double output[16]) {
    return instance_local_transform(pointInstancerPoseView(data), relative, index, output);
}
bool pointInstanceLocalTransform(const PointInstancerPoseView& data, const double relative[16],
                                size_t index, double output[16]) {
    return instance_local_transform(data, relative, index, output);
}
bool pointInstancePose(const PointInstancerData& data,uint32_t prototype,size_t index,
                       detail::InstancePose& output) {
    return pointInstancePose(pointInstancerPoseView(data),prototype,index,output);
}
bool pointInstancePose(const PointInstancerPoseView& data,uint32_t prototype,size_t index,
                       detail::InstancePose& output) {
    detail::InstancePose pose;
    if (!instance_pose_fields(data,prototype,index,pose)) return false;
    if (pose.flags) {
        const auto& q=data.orientations[index];
        pose.normalizedQuaternion={q.x,q.y,q.z,q.w};
    }
    if (!detail::normalizeInstancePose(pose)) return false;
    output=pose;return true;
}
bool pointInstancePoseUpdate(const PointInstancerPoseView& current,
                             const PointInstancerPoseView& previous,
                             uint32_t prototype,size_t index,
                             const detail::InstancePose& retained,detail::InstancePose& output) {
    detail::InstancePose pose;
    if (!instance_pose_fields(current,prototype,index,pose)) return false;
    if (pose.flags) {
        // Unchanged properties retain their exact owned span; changed arrays
        // compare just this row. No full-view scan or normalized-pose cache is
        // needed, and numerically changed mixed-motion rows normalize normally.
        const bool sameStorage=current.orientations.storage()==previous.orientations.storage() &&
            current.orientations.bytes().data()==previous.orientations.bytes().data() &&
            current.orientations.bytes().size()==previous.orientations.bytes().size();
        const bool canReuse=!previous.orientations.empty() && retained.flags==pose.flags;
        if (canReuse && sameStorage) {
            pose.normalizedQuaternion=retained.normalizedQuaternion;
            // samePose ignores signed-zero-only source changes. Its raw input
            // still advances, so zero signs may differ even when this frame
            // reuses the very same orientation span. Squaring ignores those
            // signs and division by a positive length preserves them: copying
            // current authored zeros gives the fresh normalization bit pattern.
            repair_orientation_zero_signs(current.orientations,index,pose.normalizedQuaternion);
        } else {
            const auto authored=current.orientations[index];
            if(canReuse && authored==previous.orientations[index]) {
                pose.normalizedQuaternion=retained.normalizedQuaternion;
                repair_orientation_zero_signs(authored,pose.normalizedQuaternion);
            } else {
                pose.normalizedQuaternion={authored.x,authored.y,authored.z,authored.w};
                if (!detail::normalizeInstancePose(pose)) return false;
            }
        }
    }
    output=pose;return true;
}
bool pointInstanceWorldTransform(const double local[16], const double world[16],
                                double output[16]) {
    multiply(local, world, output);
    return std::all_of(output, output + 16,
                       [](double value) { return std::isfinite(value); });
}
} // namespace ovr::source

void ovr_refresh_point_instance_bounds(Scene& scene) {
    std::array<float,3> minimum{1e30f,1e30f,1e30f};
    std::array<float,3> maximum{-1e30f,-1e30f,-1e30f};
    for (uint32_t i = 0; i < scene.npoint_instances; ++i) {
        const auto bounds = ovr::scene::pointInstanceBounds(scene, i);
        for (unsigned c = 0; c < 3; ++c) {
            minimum[c] = std::min(minimum[c], bounds.min[c]);
            maximum[c] = std::max(maximum[c], bounds.max[c]);
        }
    }
    std::copy(minimum.begin(),minimum.end(),scene.point_bounds_min);
    std::copy(maximum.begin(),maximum.end(),scene.point_bounds_max);
    scene.point_bounds_dirty = 0;
    scene.bounds_dirty = 1;
}

bool ovr_point_instance_worlds(const ovr::source::SceneReadContext& source,
    const Scene& scene, const std::vector<ovr::scene::SelectionIdentity>& identities,
    std::vector<std::array<double,16>>& worlds) {
    g_error.clear();
    if (identities.size() != size_t(scene.nmeshes) + scene.npoint_instances || scene.ngaussian_fields)
        return false;
    // Read each instancer once and each prototype-relative matrix once, even
    // when many placements reuse its meshes. No geometry or material reads.
    std::map<std::string, PointInstancer> instancers;
    std::map<std::pair<std::string,std::string>, std::array<double,16>> relatives;
    size_t remaining;
    if (!instance_limit(remaining)) return false;
    worlds.resize(scene.npoint_instances);
    for (size_t i = 0; i < scene.npoint_instances; ++i) {
        const auto& identity = identities[size_t(scene.nmeshes) + i];
        const auto prototype = scene.point_instances[i].prototype_mesh;
        if (!identity.pointInstance || prototype >= uint32_t(scene.nmeshes)) return false;
        const auto& mesh = scene.meshes[prototype];
        if (!mesh.path) return false;
        auto [entry, inserted] = instancers.try_emplace(identity.ownerPath);
        auto& instancer = entry->second;
        if (inserted) {
            instancer.path = identity.ownerPath;
            if (!read_instancer_payload(source, instancer, remaining)) return false;
        }
        const size_t index = identity.instanceIndex;
        if (index >= instancer.proto_indices.size() ||
            identity.authoredInstanceId != (instancer.ids.empty() ? int64_t(index) : instancer.ids[index]))
            return false;
        // Population may flatten a multi-mesh prototype into several targets
        // with the same authored protoIndex. Match this mesh's target too.
        size_t target = 0;
        for (; target < instancer.prototypes.size(); ++target)
            if (instancer.prototype_indices[target] == instancer.proto_indices[index] &&
                same_or_descendant(mesh.path, instancer.prototypes[target])) break;
        if (target == instancer.prototypes.size()) return false;
        const auto& root = instancer.prototypes[target];
        auto [relative, first] = relatives.try_emplace(std::make_pair(root, std::string(mesh.path)));
        if (first && !prototype_relative_transform(source, root, mesh.path, relative->second.data()))
            return false;
        if (!instance_world_transform(instancer, relative->second.data(), index, worlds[i].data()))
            return false;
    }
    return true;
}

int ovr_expand_point_instancers(
    const ovr::source::SceneReadContext& read_context, Scene* scene,
    std::vector<ovr::scene::SelectionIdentity>* identities) {
    std::string& error = g_error; // never touch g_error in a handler (see api/error.h)
    error.clear();
    try {
        return expand_impl(read_context, scene, identities);
    } catch (const std::bad_alloc&) {
        error = "allocating PointInstancer state failed";
        return 0;
    } catch (...) {
        error = "unexpected PointInstancer expansion failure";
        return 0;
    }
}

int ovr_expand_point_instancers(
    ovstage_instance_t* stage, ovstage_ordinal_t ordinal, Scene* scene,
    std::vector<ovr::scene::SelectionIdentity>* identities) {
    return ovr_expand_point_instancers(ovr::source::SceneReadContext(stage, ordinal), scene, identities);
}

extern "C" const char* ovgl_point_instancer_last_error(void) {
    return g_error.c_str();
}

extern "C" int ovgl_expand_point_instancers(
    ovstage_instance_t* stage, ovstage_ordinal_t ordinal, Scene* scene) {
    return ovr_expand_point_instancers(stage, ordinal, scene, nullptr);
}
