// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.

// SPDX-License-Identifier: Apache-2.0
#pragma once
#include "byte_payload.h"
#include <ovstage/ovstage.h>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <memory>
#include <span>
#include <string>
#include <vector>

namespace ovr::source {
enum class SceneReadStatus { Missing, Valid, Invalid };

struct SceneAttribute {
    BytePayload bytes;
    DLDataType dtype{kDLUInt, 8, 1};
    ovstage_attribute_semantic_t semantic = OVSTAGE_SEMANTIC_NONE;
    size_t element_count = 0;
    bool is_array = false;
};

// A synchronous read view. Its bytes borrow either a stable complete snapshot
// or the scoped reader's owning fallback. Never retain this view/span beyond
// that storage's lifetime, or mutate the snapshot while a view is being used.
struct SceneAttributeView {
    std::span<const uint8_t> bytes;
    DLDataType dtype{kDLUInt, 8, 1};
    ovstage_attribute_semantic_t semantic = OVSTAGE_SEMANTIC_NONE;
    size_t element_count = 0;
    bool is_array = false;
};

inline SceneAttributeView attributeView(const SceneAttribute& value) {
    return {value.bytes, value.dtype, value.semantic, value.element_count, value.is_array};
}
SceneAttributeView attributeView(SceneAttribute&&) = delete;
SceneAttributeView attributeView(const SceneAttribute&&) = delete;

// Retain one immutable payload while a scoped read is valid. Decoders and
// their change evidence can share this owner without retaining a mutable
// snapshot column or extending a public SDK read-group lifetime.
inline std::shared_ptr<const SceneAttribute> makeOwnedSceneAttribute(const SceneAttributeView& view) {
    auto value = std::make_shared<SceneAttribute>();
    value->bytes.assign(view.bytes.begin(), view.bytes.end());
    value->dtype = view.dtype;
    value->semantic = view.semantic;
    value->element_count = view.element_count;
    value->is_array = view.is_array;
    value->bytes.freeze();
    return value;
}

// Retained reads already own their bytes. Freeze before publishing the const
// attribute so data access, evidence and GPU upload can share that one value.
inline std::shared_ptr<const SceneAttribute> makeOwnedSceneAttribute(SceneAttribute&& source) {
    source.bytes.freeze();
    return std::make_shared<const SceneAttribute>(std::move(source));
}

class SceneReadContext;

// Keep this holder in the decoder's read scope. It never borrows a live SDK
// group: live reads and resolved world transforms use private owned storage.
// A snapshot-backed holder additionally requires the source snapshot to remain
// alive and stable until decoding/evidence copying has finished. The context's
// read() API remains available to callers that need an independent value.
class SceneAttributeRead : public SceneAttributeView {
public:
    SceneAttributeRead() = default;
    SceneAttributeRead(const SceneAttributeRead&) = delete;
    SceneAttributeRead& operator=(const SceneAttributeRead&) = delete;
    SceneAttributeRead(SceneAttributeRead&&) = delete;
    SceneAttributeRead& operator=(SceneAttributeRead&&) = delete;

    // Defined alongside SceneReadContext in scene_read_context.h.
    SceneReadStatus read(const SceneReadContext& context,
                         const std::string& path, const std::string& name,
                         std::string& error,
                         size_t maximum_bytes = std::numeric_limits<size_t>::max()) &;
    const SceneAttributeView& view() const & noexcept { return *this; }
    const SceneAttributeView& view() const && = delete;

private:
    SceneAttribute owned_fallback_;
};
} // namespace ovr::source
