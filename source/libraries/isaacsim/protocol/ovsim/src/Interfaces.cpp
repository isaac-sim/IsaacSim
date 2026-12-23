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

#include <isaacsim/protocol/ovsim/Call.hpp>
#include <isaacsim/protocol/ovsim/IWorldStateConnection.hpp>
#include <isaacsim/protocol/ovsim/IWorldStateListener.hpp>

namespace isaacsim
{
namespace protocol
{
namespace ovsim
{

// The interfaces' key functions, so their type information comes from this library alone.

IClientCall::~IClientCall() = default;

IWorldStateConnection::~IWorldStateConnection() = default;

IWorldStateListener::~IWorldStateListener() = default;

} // namespace ovsim
} // namespace protocol
} // namespace isaacsim
