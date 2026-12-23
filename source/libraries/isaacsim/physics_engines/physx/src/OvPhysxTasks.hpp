// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#pragma once

#include <isaacsim/common/logging/Logging.hpp>
#include <ovphysx/ovphysx.h>
#include <ovphysx/ovphysx_types.h>

#include <cstddef>
#include <string>
#include <string_view>

namespace isaacsim
{
namespace physics_engines
{
namespace physx
{
namespace details
{

/**
 * @brief Outcome of an ovphysx task, with the reasons ovphysx gave for a failure.
 */
struct TaskResult
{
    ovphysx_api_status_t status{ OVPHYSX_API_SUCCESS }; //!< Enqueue status if it failed; otherwise the wait status.
    //! ovphysx's error for a failed enqueue or wait (not for a timeout), then the reason of each failed task the wait
    //! collected; empty when nothing failed.
    std::string error;
};

/**
 * @brief Returns ovphysx's error for the last failed call on this thread.
 * @return The error, or an empty string if the last call succeeded.
 */
inline std::string lastError()
{
    const ovphysx_string_t error = ovphysx_get_last_error();
    return std::string(error.ptr ? error.ptr : "", error.ptr ? error.length : 0);
}

/**
 * @brief Waits for an enqueued ovphysx task and logs any task errors it reports.
 * @param[in] handle ovphysx instance handle that enqueued the task.
 * @param[in] task Enqueue result; a failed enqueue status is returned without waiting.
 * @param[in] timeout Wait timeout; waits indefinitely by default.
 * @return The enqueue status if it failed; otherwise the wait result. A failure carries ovphysx's error, and the
 *         reason of each failed task, which ovphysx gives only while the wait result lives.
 * @note A successful enqueue proves admission only. Retained task errors must be read before destroying the wait
 *       result, which acknowledges that task's outcome.
 */
inline TaskResult completeTask(ovphysx_instance_handle_t handle,
                               ovphysx_enqueue_result_t task,
                               ovphysx_timeout_t timeout = OVPHYSX_TIMEOUT_INFINITE)
{
    if (task.status != OVPHYSX_API_SUCCESS)
    {
        return { task.status, lastError() };
    }
    // Destroys the wait result on every exit, including a throw while the error is built.
    struct WaitResult
    {
        ovphysx_wait_task_result_t wait{};
        WaitResult() = default;
        WaitResult(const WaitResult&) = delete;
        WaitResult& operator=(const WaitResult&) = delete;
        ~WaitResult()
        {
            ovphysx_destroy_wait_task_result(&wait);
        }
    } owned;
    const ovphysx_wait_task_result_t& wait = owned.wait;
    TaskResult result{ ovphysx_wait_task(handle, task, timeout, &owned.wait).status, {} };
    if (result.status != OVPHYSX_API_SUCCESS && result.status != OVPHYSX_API_TIMEOUT)
    {
        // Read before the task-error lookups below, which are ovphysx calls that replace it.
        result.error = lastError();
    }
    if (wait.num_errors > 0)
    {
        const isaacsim::common::logging::Logger logger("isaacsim.physics_engines.physx");
        const char* separator = result.error.empty() ? "" : ": ";
        for (size_t i = 0; i < wait.num_errors; ++i)
        {
            const ovphysx_string_t error = ovphysx_get_last_task_error(handle, wait.error_tasks[i]);
            const std::string_view reason(error.ptr ? error.ptr : "", error.ptr ? error.length : 0);
            ISAACSIM_LOG_ERROR(logger, "OVPhysX task failed: {}", reason);
            if (!reason.empty())
            {
                result.error.append(separator).append(reason);
                separator = "; ";
            }
        }
    }
    return result;
}

} // namespace details
} // namespace physx
} // namespace physics_engines
} // namespace isaacsim
