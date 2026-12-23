// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
#pragma once
#include "provider/source/scene_attribute_view.h"

namespace ovr::provider::collection {
// A synchronous geometry read borrows a stable acquired snapshot. Live-source
// collection keeps the ordinary owned/batched reader. Neither form lets a
// native SDK group escape its read scope. Keep this holder alive through the
// decoder, and the source snapshot unchanged until collection returns.
class AttributeValue {
public:
    bool read(const ovr::source::SceneReadContext& context,
              const std::string& path, const std::string& attribute,
              DLDataType* type = nullptr,
              ovstage_attribute_semantic_t* semantic = nullptr);
    const uint8_t* data() const { return bytes_.data(); }
    size_t size() const { return bytes_.size(); }
    bool empty() const { return bytes_.empty(); }
    std::span<const uint8_t> view() const { return bytes_; }

private:
    ovr::source::SceneAttributeRead snapshot_;
    std::vector<uint8_t> owned_;
    std::span<const uint8_t> bytes_;
};
} // namespace ovr::provider::collection
