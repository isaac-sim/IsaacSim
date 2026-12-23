// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#pragma once

#include <isaacsim/viewports/manager/Frame.hpp>
#include <isaacsim/viewports/visualizers/Export.h>

#include <chrono>
#include <cstddef>
#include <memory>
#include <optional>
#include <string>

namespace isaacsim
{
namespace viewports
{
namespace visualizers
{
/** @brief Thread-safe retained outcome of one scene-owner command. */
class ISAACSIM_VIEWPORTS_VISUALIZERS_API CommandReceipt
{
public:
    /** @brief Create a pending receipt. */
    CommandReceipt();
    ~CommandReceipt();
    /**
     * @brief Resolve once with an authoritative result; duplicate completion is an error.
     * @param[in] result Result stored as the applied outcome.
     * @throws std::logic_error If the receipt is already resolved or rejected.
     */
    void resolve(manager::Metadata result);
    /**
     * @brief Reject once with a diagnostic, preserving an inspectable failed outcome.
     * @param[in] error Diagnostic stored as the failed outcome.
     * @throws std::logic_error If the receipt is already resolved or rejected.
     */
    void reject(std::string error);
    /**
     * @brief Read pending/applied/failed status without blocking.
     * @return JSON object whose state is "pending", "applied" with a result, or "failed" with an error.
     */
    manager::Metadata status() const;
    /**
     * @brief Wait for resolution for at most the supplied duration.
     * @param[in] timeout Maximum time to block the calling thread.
     * @return True when the receipt is resolved or rejected, false on timeout.
     */
    bool wait(std::chrono::milliseconds timeout) const;

private:
    class State;
    std::unique_ptr<State> m_state;
};

/** @brief Result of CommandLedger::reserve(). */
struct CommandReservation
{
    /** @brief Receipt of the command, shared by every reservation of its identifier. */
    std::shared_ptr<CommandReceipt> receipt;
    /** @brief True when this call reserved the identifier first and owns the execution. */
    bool first = false;
    /** @brief Identifier of the completed command that this call evicted to make room, if any. */
    std::optional<std::string> evicted;
};

/** @brief Bounded command deduplication; completed receipts are evicted oldest-first, pending work never is. */
class ISAACSIM_VIEWPORTS_VISUALIZERS_API CommandLedger
{
public:
    /**
     * @brief Set a positive maximum of pending and completed commands retained in this process.
     * @param[in] capacity Maximum number of retained commands.
     * @throws std::invalid_argument If @p capacity is zero.
     */
    explicit CommandLedger(size_t capacity = 256);
    ~CommandLedger();
    /**
     * @brief Return the original receipt and whether this caller owns the first execution.
     * @details When the ledger is full, a new identifier evicts the oldest completed command, and the reservation
     * names it.
     * @param[in] id Command identifier of 1 to 128 bytes.
     * @param[in] signature Arguments of the command; a repeated identifier must use the same signature.
     * @return Receipt of the command, whether this call reserved it first, and the evicted identifier.
     * @throws std::invalid_argument If @p id is empty or longer than 128 bytes, @p id was reserved with a different
     *         signature, or the ledger is full of pending commands.
     */
    CommandReservation reserve(const std::string& id, const std::string& signature);
    /**
     * @brief Query the retained outcome, or unknown after eviction or before submission.
     * @param[in] id Command identifier.
     * @return CommandReceipt::status() of the command, or a JSON object whose state is "unknown".
     */
    manager::Metadata status(const std::string& id) const;

private:
    class State;
    std::unique_ptr<State> m_state;
};

}
}
}
