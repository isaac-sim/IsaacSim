// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.

// SPDX-License-Identifier: Apache-2.0
#pragma once
#include "provider/scene/transform_transaction.h"
#include <ovstage/ovstage.h>
#include <memory>
#include <string>
#include <vector>

namespace ovr::source {
// Optional native SDK interoperability. Stage admission and topology remain on
// the ordinary OVStage path. A refused latest-state view uses public reads.
class FabricWorldReader {
public:
    explicit FabricWorldReader(std::vector<std::string> paths);
    ~FabricWorldReader();
    FabricWorldReader(FabricWorldReader&&) noexcept;
    FabricWorldReader& operator=(FabricWorldReader&&) noexcept;
    bool read(ovstage_instance_t*, ovstage_ordinal_t,
              std::vector<scene::TransformEdit>& edits);
private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
};
} // namespace ovr::source
