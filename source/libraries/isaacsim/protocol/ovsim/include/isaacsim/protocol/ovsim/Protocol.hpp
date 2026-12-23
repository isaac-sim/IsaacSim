// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
// http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

/**
 * @file
 * @brief Identity of the OV Sim protocols this module carries.
 * @details The generated protobuf messages and the value codec are build-private: modules built with this library
 * include them, while the installed SDK exposes no protobuf types.
 */

#pragma once

#include <string_view>

namespace isaacsim
{
namespace protocol
{
namespace ovsim
{

/**
 * @brief Revision of omniverse-simulation-internal that the protocol files are copied from.
 */
inline constexpr std::string_view g_kProtocolRevision = "e43178dfb6d6889f4dd702deb87aaf9b3461d7f3";

/**
 * @brief Protobuf package of the World State service.
 */
inline constexpr std::string_view g_kWorldStatePackage = "nvidia.omniverse.simulation.worldstate.v1";

/**
 * @brief Protobuf package of the Control Plane service.
 */
inline constexpr std::string_view g_kControlPlanePackage = "nvidia.omniverse.simulation.v1";

} // namespace ovsim
} // namespace protocol
} // namespace isaacsim
