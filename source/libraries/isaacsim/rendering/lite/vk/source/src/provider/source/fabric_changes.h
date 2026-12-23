// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.

// SPDX-License-Identifier: Apache-2.0
#pragma once
#include <ovstage/ovstage.h>
#include <map>
#include <memory>
#include <set>
#include <string>

namespace ovr::source {
using ChangedCells = std::map<std::string, std::set<std::string>>;

// Owns one native listener while its attached OVStage and provider stay alive.
// Capture copies and consumes its protected window. Until acknowledge succeeds,
// subsequent capture requires a full snapshot. Acknowledge only after scene
// publication; it is local and never consumes writes arriving after capture.
// Calls on one instance are serialized by its renderer owner.
class FabricChanges {
public:
    explicit FabricChanges(ovstage_instance_t*);
    ~FabricChanges();
    FabricChanges(const FabricChanges&) = delete;
    FabricChanges& operator=(const FabricChanges&) = delete;
    bool capture(ovstage_ordinal_t, ChangedCells&, bool& requiresFull);
    bool acknowledge(ovstage_ordinal_t);
    bool close(); // Call before dropping the attached stage; failure is retryable.
    bool available() const;
private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
};
}
