// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#pragma once

namespace isaacsim
{
namespace usd
{
namespace openusd
{
namespace details
{
/** @brief Register bundled schemas once, after the host has initialized OpenUSD's shared libraries. */
void ensureSchemasRegistered();
} // namespace details
} // namespace openusd
} // namespace usd
} // namespace isaacsim
