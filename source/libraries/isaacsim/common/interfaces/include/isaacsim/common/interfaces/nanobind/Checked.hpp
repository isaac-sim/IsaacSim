// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
#pragma once

/// @cond INTERNAL_BINDINGS

#include <isaacsim/common/interfaces/Types.hpp>

#include <utility>

namespace isaacsim
{
namespace common
{
namespace interfaces
{
namespace bindings
{

/**
 * @brief Return a successful value or raise StatusError.
 * @param[in] result Result of an operation.
 * @return The value of @p result.
 * @throws StatusError With the error of @p result if it holds one.
 */
template <class Value>
Value checked(Result<Value> result)
{
    return std::move(result).getValue();
}

} // namespace bindings
} // namespace interfaces
} // namespace common
} // namespace isaacsim

/// @endcond
