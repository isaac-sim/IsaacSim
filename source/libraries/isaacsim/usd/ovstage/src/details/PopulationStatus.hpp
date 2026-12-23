// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#pragma once

#include <isaacsim/common/interfaces/Types.hpp>

#include <stdexcept>

namespace isaacsim
{
namespace usd
{
namespace ovstage
{
namespace details
{
/**
 * @brief Run a population call and report what it throws as a status, as simulation hosts report participant failures.
 * @param[in] apply The call, such as applyPopulation().
 * @return Success; a StatusError's or bare Status's own status; StatusCode::eNotFound for std::invalid_argument (a
 * stage that is not open, or nothing registered); StatusCode::ePreconditionFailed for another std::logic_error
 * (exclusive use); or StatusCode::eInternalError for any other std::exception.
 */
template <class Apply>
common::interfaces::Result<void> toPopulationStatus(Apply&& apply)
{
    using common::interfaces::Status;
    using common::interfaces::StatusCode;
    const auto failed = [](StatusCode code, const std::exception& error) {
        return common::interfaces::Unexpected(Status{ code, error.what(), {} });
    };
    try
    {
        apply();
        return {};
    }
    catch (const common::interfaces::StatusError& error)
    {
        return common::interfaces::Unexpected(error.getStatus());
    }
    catch (const std::invalid_argument& error)
    {
        return failed(StatusCode::eNotFound, error);
    }
    catch (const std::logic_error& error)
    {
        return failed(StatusCode::ePreconditionFailed, error);
    }
    catch (const std::exception& error)
    {
        return failed(StatusCode::eInternalError, error);
    }
    catch (const Status& status)
    {
        // Native helpers that seal and query the stage throw a bare Status.
        return common::interfaces::Unexpected(status);
    }
}
} // namespace details
} // namespace ovstage
} // namespace usd
} // namespace isaacsim
