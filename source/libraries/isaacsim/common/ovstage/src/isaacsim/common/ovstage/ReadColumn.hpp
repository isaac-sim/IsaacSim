// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#pragma once

#include <ovstage/ovstage.h>
#include <ovx/path_dictionary/path_dictionary.h>

#include <cstddef>
#include <cstdint>
#include <optional>
#include <utility>
#include <vector>

namespace isaacsim
{
namespace common
{
namespace ovstage
{

/**
 * @brief Borrow one attribute column and its group's prim-row layout.
 * @details Every borrowed pointer remains valid only while the original native group is acquired.
 * This view does not acquire or release the group.
 */
struct ReadColumnView : ovstage_read_column_t
{
    /** @brief Logical prim rows shared by the column's group. */
    ovstage_prim_group_t prims{};
};

/**
 * @brief Project a native ordinal onto the application's nonnegative timeline.
 * @param[in] ordinal Native ordinal, including initial data older than ordinal zero.
 * @return Zero for negative ordinals; the ordinal otherwise.
 */
inline uint64_t timelineOrdinal(ovstage_ordinal_t ordinal)
{
    return ordinal < 0 ? 0 : static_cast<uint64_t>(ordinal);
}

/**
 * @brief Borrow a column with the prim-row layout of its native group.
 * @param[in] group Acquired native group that outlives the view.
 * @param[in] column Column belonging to the group.
 * @return A non-owning column view.
 */
inline ReadColumnView readColumnView(const ovstage_read_group_t& group, const ovstage_read_column_t& column)
{
    return { column, group.prims };
}

/**
 * @brief Borrow the only column of a group read for a single attribute.
 * @param[in] group Acquired native group that outlives the view.
 * @return The column view, or nothing when the group does not hold exactly one column.
 */
inline std::optional<ReadColumnView> singleColumnView(const ovstage_read_group_t& group)
{
    if (group.column_count != 1 || !group.columns)
    {
        return std::nullopt;
    }
    return readColumnView(group, group.columns[0]);
}

/**
 * @brief Get the path-list index of one logical prim row.
 * @param[in] prims Prim layout of an acquired group.
 * @param[in] row Logical prim row.
 * @return Index into `prims.list`.
 */
inline size_t primListIndex(const ovstage_prim_group_t& prims, size_t row)
{
    return prims.index_map ? static_cast<size_t>(prims.index_map[row]) : static_cast<size_t>(prims.offset) + row;
}

/**
 * @brief Resolve the prim identity of every logical row of an acquired group.
 * @param[in] dictionary Path dictionary that owns the group's prim list.
 * @param[in] prims Prim layout of the group, whose list may differ from the query's.
 * @param[out] identities One identity per row.
 * @return False if the dictionary cannot list a row's prim.
 */
inline bool listPrims(path_dictionary_instance_t* dictionary,
                      const ovstage_prim_group_t& prims,
                      std::vector<ovx_primpath_t>& identities)
{
    identities.assign(prims.count, OVX_INVALID_PRIMPATH);
    size_t listed = 0;
    if (!prims.index_map)
    {
        const auto result = path_dictionary_get_paths_from_path_list(
            dictionary, prims.list, prims.offset, prims.count, identities.data(), &listed);
        if (result.status != OVX_API_SUCCESS)
        {
            path_dictionary_release_error(dictionary, result.error);
            return false;
        }
        return listed == prims.count;
    }
    for (size_t row = 0; row < prims.count; ++row)
    {
        size_t count = 0;
        const auto result = path_dictionary_get_paths_from_path_list(
            dictionary, prims.list, prims.index_map[row], 1, &identities[row], &count);
        if (result.status != OVX_API_SUCCESS)
        {
            path_dictionary_release_error(dictionary, result.error);
            return false;
        }
        listed += count;
    }
    return listed == prims.count;
}

/**
 * @brief Fetch one native group through the batch API.
 * @param[in] stage Native stage.
 * @param[in] read Acquired read handle.
 * @param[in] timeout Maximum wait in nanoseconds, or an OVStage timeout sentinel.
 * @param[out] group Acquired group on success; release it exactly once after consuming every column.
 * @return The native fetch status, or OVSTAGE_ERROR_INVALID_ARGUMENT for an invalid successful batch count.
 */
inline ovstage_api_status_t fetchReadGroup(ovstage_instance_t* stage,
                                           ovstage_read_handle_t read,
                                           ovstage_timeout_ns_t timeout,
                                           ovstage_read_group_t* group)
{
    size_t count = 0;
    const auto status = ovstage_fetch_read_next(stage, read, timeout, group, 1, &count);
    return status == OVSTAGE_OK && count != 1 ? OVSTAGE_ERROR_INVALID_ARGUMENT : status;
}

/**
 * @brief Release one acquired native group and every column it owns.
 * @param[in] stage Stage that produced the group.
 * @param[in] group Original acquired native descriptor.
 * @return The native group-release status.
 */
inline ovstage_api_status_t releaseReadGroup(ovstage_instance_t* stage, const ovstage_read_group_t* group)
{
    return ovstage_release_groups(stage, group, 1);
}

/**
 * @brief Wait for an enqueued native operation and free it, ignoring its outcome; a failed enqueue is ignored.
 * @param[in] stage Native stage.
 * @param[in] operation Enqueued operation.
 */
inline void waitAndReleaseOperation(ovstage_instance_t* stage, ovstage_enqueue_result_t operation) noexcept
{
    if (operation.status == OVSTAGE_OK)
    {
        ovstage_wait_op(stage, operation.op_index, OVSTAGE_TIMEOUT_INFINITE, nullptr);
        ovstage_release_op(stage, operation.op_index);
    }
}

/**
 * @brief Check whether a column carries a value for one logical prim row.
 * @param[in] column Column of an acquired native group.
 * @param[in] row Logical prim row.
 * @return True when the column has no mask, or its mask selects the row.
 */
inline bool rowPresent(const ReadColumnView& column, size_t row)
{
    return !column.data.mask || (row < column.data.count && (column.data.mask[row / 64] & (uint64_t{ 1 } << (row % 64))));
}

/**
 * @class ReadGroupLease
 * @brief Own one fetched native group and release it exactly once, including when its consumer throws.
 * @details The stage must outlive the lease, and the lease must be released before its read handle.
 */
class ReadGroupLease
{
public:
    ReadGroupLease() = default;

    ~ReadGroupLease()
    {
        reset();
    }

    ReadGroupLease(const ReadGroupLease&) = delete;
    ReadGroupLease& operator=(const ReadGroupLease&) = delete;

    ReadGroupLease(ReadGroupLease&& other) noexcept
        : m_stage(std::exchange(other.m_stage, nullptr)), m_group(std::exchange(other.m_group, {}))
    {
    }

    ReadGroupLease& operator=(ReadGroupLease&& other) noexcept
    {
        if (this != &other)
        {
            reset();
            m_stage = std::exchange(other.m_stage, nullptr);
            m_group = std::exchange(other.m_group, {});
        }
        return *this;
    }

    /**
     * @brief Release the held group, then fetch and hold the next one.
     * @param[in] stage Native stage.
     * @param[in] read Acquired read handle.
     * @param[in] timeout Maximum wait in nanoseconds, or an OVStage timeout sentinel.
     * @return The status of fetchReadGroup(); the lease holds a group only on OVSTAGE_OK.
     */
    ovstage_api_status_t fetch(ovstage_instance_t* stage,
                               ovstage_read_handle_t read,
                               ovstage_timeout_ns_t timeout = OVSTAGE_TIMEOUT_INFINITE)
    {
        reset();
        ovstage_read_group_t group{};
        const auto status = fetchReadGroup(stage, read, timeout, &group);
        if (status == OVSTAGE_OK)
        {
            m_stage = stage;
            m_group = group;
        }
        return status;
    }

    /**
     * @brief Release the held group, if any.
     */
    void reset() noexcept
    {
        release();
    }

    /**
     * @brief Release the held group now, for a caller that reports a failed release.
     * @return The native group-release status, or OVSTAGE_OK when no group is held.
     */
    ovstage_api_status_t release() noexcept
    {
        if (!m_stage)
        {
            return OVSTAGE_OK;
        }
        const auto status = releaseReadGroup(std::exchange(m_stage, nullptr), &m_group);
        m_group = {};
        return status;
    }

    /**
     * @brief Check whether the lease holds a group.
     * @return True after a successful fetch() until reset().
     */
    explicit operator bool() const noexcept
    {
        return m_stage != nullptr;
    }

    /**
     * @brief Borrow the held group.
     * @return The original native descriptor, valid until the lease releases it.
     */
    const ovstage_read_group_t& get() const noexcept
    {
        return m_group;
    }

    /**
     * @brief Borrow the held group.
     * @return The original native descriptor, valid until the lease releases it.
     */
    const ovstage_read_group_t* operator->() const noexcept
    {
        return &m_group;
    }

private:
    ovstage_instance_t* m_stage = nullptr;
    ovstage_read_group_t m_group{};
};

/**
 * @class ReadLease
 * @brief Own a native read handle and release it once, after waiting for the release to complete.
 * @details Declare group leases after the read lease that produced them so they are released first.
 */
class ReadLease
{
public:
    /**
     * @brief Create an empty lease; a native read call fills getHandleSlot().
     * @param[in] stage Native stage, which must outlive the lease.
     */
    explicit ReadLease(ovstage_instance_t* stage) noexcept : m_stage(stage)
    {
    }

    ~ReadLease()
    {
        waitAndReleaseOperation(m_stage, release());
    }

    ReadLease(const ReadLease&) = delete;
    ReadLease& operator=(const ReadLease&) = delete;

    /**
     * @brief Enqueue the release of the held read now, for a caller that reports how it completes.
     * @details Release every group of the read first. The lease gives up the handle either way.
     * @return The enqueued release, which the caller waits for and frees; OVSTAGE_ERROR_INVALID_ARGUMENT when no read
     * is held.
     */
    ovstage_enqueue_result_t release() noexcept
    {
        if (m_handle == OVSTAGE_INVALID_READ_HANDLE)
        {
            return { OVSTAGE_ERROR_INVALID_ARGUMENT, OVSTAGE_INVALID_OP_ID };
        }
        return ovstage_release_read(m_stage, std::exchange(m_handle, OVSTAGE_INVALID_READ_HANDLE));
    }

    /**
     * @brief Get the slot a native read call fills with its handle.
     * @return Address of the owned read handle.
     */
    ovstage_read_handle_t* getHandleSlot() noexcept
    {
        return &m_handle;
    }

    /**
     * @brief Get the owned read handle.
     * @return The handle, or OVSTAGE_INVALID_READ_HANDLE before a read call filled it.
     */
    ovstage_read_handle_t get() const noexcept
    {
        return m_handle;
    }

    /**
     * @brief Fetch the next group of this read into a lease.
     * @param[in,out] group Lease that releases its previous group and holds the fetched one.
     * @return The status of ReadGroupLease::fetch().
     */
    ovstage_api_status_t fetch(ReadGroupLease& group) const
    {
        return group.fetch(m_stage, m_handle);
    }

private:
    ovstage_instance_t* m_stage;
    ovstage_read_handle_t m_handle = OVSTAGE_INVALID_READ_HANDLE;
};

/**
 * @class OperationLease
 * @brief Own an enqueued native operation and wait for and free it once, including when its consumer throws.
 * @details Declare it after the lease of any handle the operation uses, so the operation completes first.
 */
class OperationLease
{
public:
    /**
     * @brief Take ownership of an enqueued operation.
     * @param[in] stage Native stage, which must outlive the lease.
     * @param[in] operation Enqueue result; a failed enqueue holds nothing to free.
     */
    OperationLease(ovstage_instance_t* stage, ovstage_enqueue_result_t operation) noexcept
        : m_stage(stage), m_operation(operation)
    {
    }

    ~OperationLease()
    {
        waitAndReleaseOperation(m_stage, release());
    }

    OperationLease(const OperationLease&) = delete;
    OperationLease& operator=(const OperationLease&) = delete;

    /**
     * @brief Get the held enqueue result.
     * @return The result, or a failed status once release() gave it up.
     */
    const ovstage_enqueue_result_t& get() const noexcept
    {
        return m_operation;
    }

    /**
     * @brief Give up the held operation, for a caller that waits for it and reports how it completes.
     * @return The held enqueue result; the caller waits for and frees it.
     */
    ovstage_enqueue_result_t release() noexcept
    {
        return std::exchange(m_operation, { OVSTAGE_ERROR_INVALID_ARGUMENT, OVSTAGE_INVALID_OP_ID });
    }

private:
    ovstage_instance_t* m_stage;
    ovstage_enqueue_result_t m_operation;
};

/**
 * @class PathListLease
 * @brief Own a reference to a native prim path list and release it once.
 * @details Declare query leases built from the list after it so they are released first.
 */
class PathListLease
{
public:
    /**
     * @brief Create an empty lease; a dictionary call fills getHandleSlot().
     * @param[in] dictionary Path dictionary, which must outlive the lease.
     */
    explicit PathListLease(path_dictionary_instance_t* dictionary) noexcept : m_dictionary(dictionary)
    {
    }

    ~PathListLease()
    {
        release();
    }

    /**
     * @brief Release the held list now, for a caller that reports the outcome.
     * @return False if the dictionary refused the release; the lease no longer holds the list either way.
     */
    bool release() noexcept
    {
        if (m_list == OVX_INVALID_PRIMPATH_LIST)
        {
            return true;
        }
        const auto result =
            path_dictionary_release_path_list_reference(m_dictionary, std::exchange(m_list, OVX_INVALID_PRIMPATH_LIST));
        return result.status == OVX_API_SUCCESS;
    }

    PathListLease(const PathListLease&) = delete;
    PathListLease& operator=(const PathListLease&) = delete;

    /**
     * @brief Get the slot a dictionary call fills with the list.
     * @return Address of the owned list handle; reset it to OVX_INVALID_PRIMPATH_LIST when the call fails.
     */
    ovx_primpath_list_t* getHandleSlot() noexcept
    {
        return &m_list;
    }

    /**
     * @brief Get the owned list.
     * @return The list, or OVX_INVALID_PRIMPATH_LIST.
     */
    ovx_primpath_list_t get() const noexcept
    {
        return m_list;
    }

private:
    path_dictionary_instance_t* m_dictionary;
    ovx_primpath_list_t m_list = OVX_INVALID_PRIMPATH_LIST;
};

/**
 * @class QueryLease
 * @brief Own a native query handle and release it once, after waiting for the release to complete.
 * @details Declare read leases after the query lease they read through so they are released first.
 */
class QueryLease
{
public:
    /**
     * @brief Create an empty lease; a native query call fills getHandleSlot().
     * @param[in] stage Native stage, which must outlive the lease.
     */
    explicit QueryLease(ovstage_instance_t* stage) noexcept : m_stage(stage)
    {
    }

    ~QueryLease()
    {
        waitAndReleaseOperation(m_stage, release());
    }

    /**
     * @brief Enqueue the release of the held query now, for a caller that reports how it completes.
     * @details Call it only while get() holds a query. The lease gives up the handle either way, so a release that
     * fails to enqueue is not retried.
     * @return The enqueued release, which the caller waits for and frees; OVSTAGE_ERROR_INVALID_ARGUMENT when no query
     * is held.
     */
    ovstage_enqueue_result_t release() noexcept
    {
        if (m_handle == OVSTAGE_INVALID_QUERY_HANDLE)
        {
            return { OVSTAGE_ERROR_INVALID_ARGUMENT, OVSTAGE_INVALID_OP_ID };
        }
        return ovstage_release_query(m_stage, std::exchange(m_handle, OVSTAGE_INVALID_QUERY_HANDLE));
    }

    QueryLease(const QueryLease&) = delete;
    QueryLease& operator=(const QueryLease&) = delete;

    /**
     * @brief Get the slot a native query call fills with its handle.
     * @return Address of the owned query handle.
     */
    ovstage_query_handle_t* getHandleSlot() noexcept
    {
        return &m_handle;
    }

    /**
     * @brief Get the owned query handle.
     * @return The handle, or OVSTAGE_INVALID_QUERY_HANDLE before a query call filled it.
     */
    ovstage_query_handle_t get() const noexcept
    {
        return m_handle;
    }

private:
    ovstage_instance_t* m_stage;
    ovstage_query_handle_t m_handle = OVSTAGE_INVALID_QUERY_HANDLE;
};

} // namespace ovstage
} // namespace common
} // namespace isaacsim
