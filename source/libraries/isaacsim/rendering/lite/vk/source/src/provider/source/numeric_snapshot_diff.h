// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
#pragma once
#include "numeric_snapshot_read.h"

namespace ovr::source {
enum class NumericColumnChange { Value, Provenance };

// Compare complete acquisitions from one still-live stage. The callback borrows
// values from the two owners; an empty optional means absent. This includes disappeared
// prims which fresh match-all range queries cannot report. No names or payload
// copies are constructed. Callers must publish the replacement snapshot even
// when only provenance changes, and must classify transform authority per prim.
// Invalid coverage/identity is rejected before invoking any callback.
template<class Visit>
bool visitNumericSnapshotChanges(ovstage_instance_t* stage,
        ovstage_ordinal_t before_ordinal, const NumericSnapshotRead& before,
        ovstage_ordinal_t after_ordinal, const NumericSnapshotRead& after, Visit&& visit) {
    if (!stage || before_ordinal > after_ordinal || !before.sameScope(after) || !before.complete() || !after.complete() ||
        !before.matches(stage, before_ordinal) || !after.matches(stage, after_ordinal)) return false;
    for (const auto& [prim, columns] : after.records()) {
        const auto old = before.recordView(prim);
        for (const auto& [attribute, current] : columns) {
            const auto previous = old ? old->find(attribute) : std::nullopt;
            if (!previous || !equalColumnValue(*previous, current))
                visit(prim, attribute, previous, std::optional(current), NumericColumnChange::Value);
            else if (previous->ordinal != current.ordinal || previous->recorded != current.recorded)
                visit(prim, attribute, previous, std::optional(current), NumericColumnChange::Provenance);
        }
    }
    for (const auto& [prim, columns] : before.records()) {
        const auto now = after.recordView(prim);
        for (const auto& [attribute, previous] : columns)
            if (!now || !now->find(attribute))
                visit(prim, attribute, std::optional(previous), std::optional<ColumnValueView>{}, NumericColumnChange::Value);
    }
    return true;
}
} // namespace ovr::source
