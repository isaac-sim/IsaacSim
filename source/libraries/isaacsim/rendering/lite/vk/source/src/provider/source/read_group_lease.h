// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
#pragma once
#include "read_column.h"
#include <ovstage/ovstage.h>
#include <atomic>
#include <stdexcept>
#include <utility>

namespace ovr::source {
// Shared by a scoped acquisition and its workers. The acquisition must inspect
// this status after joining all consumers, including failure/cancellation paths.
// A failed release is never retried: the SDK may already have retired storage.
class ReadGroupReleaseStatus {
    friend class ReadGroupLease;
    std::atomic<ovstage_api_status_t> first_{OVSTAGE_OK};
    void record(ovstage_api_status_t status) noexcept {
        if (status != OVSTAGE_OK) {
            auto expected = OVSTAGE_OK;
            first_.compare_exchange_strong(expected, status);
        }
    }
public:
    ovstage_api_status_t status() const noexcept { return first_.load(); }
};

// Own the ORIGINAL fetched descriptor, not a ReadGroupView adapter. Fetching
// another group does not invalidate this lease. Worker consumption may borrow
// tensors while this owner lives, then release from that worker's thread.
// The stage and release-status owner MUST outlive every lease. The enclosing
// acquisition joins consumers before detaching/destroying the source instance;
// this type does not add an instance reference or GPU synchronization.
// Storage validity also does not establish historical snapshot isolation from
// concurrent source mutations; the caller still controls the read/write scope.
class ReadGroupLease {
    ovstage_instance_t* stage_{};
    ovstage_read_group_t group_{};
    ReadGroupReleaseStatus* status_{};
public:
    ReadGroupLease() = default;
    ReadGroupLease(ovstage_instance_t* stage, ovstage_read_group_t& fetched,
                   ReadGroupReleaseStatus& status) {
        if (!stage || fetched.read_group_id == OVSTAGE_INVALID_READ_GROUP_ID)
            throw std::invalid_argument("Cannot own an invalid read group");
        stage_ = stage;
        status_ = &status;
        group_ = std::exchange(fetched, {});
    }
    ReadGroupLease(const ReadGroupLease&) = delete;
    ReadGroupLease& operator=(const ReadGroupLease&) = delete;
    ReadGroupLease(ReadGroupLease&& other) noexcept
        : stage_(std::exchange(other.stage_, nullptr)), group_(std::exchange(other.group_, {})),
          status_(std::exchange(other.status_, nullptr)) {}
    ReadGroupLease& operator=(ReadGroupLease&& other) noexcept {
        if (this != &other) {
            close();
            stage_ = std::exchange(other.stage_, nullptr);
            group_ = std::exchange(other.group_, {});
            status_ = std::exchange(other.status_, nullptr);
        }
        return *this;
    }
    ~ReadGroupLease() { close(); }
    explicit operator bool() const noexcept { return stage_ != nullptr; }
    const ovstage_read_group_t& get() const noexcept { return group_; }
    ovstage_api_status_t close() noexcept {
        if (!stage_) return OVSTAGE_OK;
        auto* stage = std::exchange(stage_, nullptr);
        const auto group = std::exchange(group_, {});
        auto* status = std::exchange(status_, nullptr);
        const auto result = release_read_group(stage, &group);
        status->record(result);
        return result;
    }
};
} // namespace ovr::source
